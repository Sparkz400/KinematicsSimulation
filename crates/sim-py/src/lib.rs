//! The Python module `kinematics_sim`: the simulator's machines, configs, runs, analyses, verdicts with their bands
//! and the catalogue sizing, as `sim-cli` has them, for notebooks and scripts. Results come as NumPy arrays and as
//! dicts of equal-length columns, which `pandas.DataFrame(result)` takes as they are. The type stubs are in
//! `python/kinematics_sim/kinematics_sim.pyi`; `docs/python.md` has the guide.
//!
//! Every long call releases the GIL, so Python threads can run several at once.

mod design;
mod export;
mod insight;
mod practice;

use numpy::{PyArray1, PyArray2};
use pyo3::exceptions::{PyKeyError, PyOverflowError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyBool, PyDict, PyList, PyString};
use sim_components::analysis::{
    CycleLoad, SWEEP_POINTS, analyse_cycle_with, analyse_trajectory_with, bounds, default_sweep_amplitude,
    frequency_sweep, log_spaced, verdict_bands, verdict_bands_sampled,
};
use sim_components::identify::{BELT_STIFFNESS_KEY, fit_joints, fit_move_stiffness, fit_rigid, fit_sweep, parse_sweep};
use sim_components::import::{Imported, Mapping, decode, import};
use sim_components::motor_fit::{
    Estimate, Identified, TwoMass, frequency_response, ringing, two_mass, two_mass_from_ringing,
};
use sim_components::sim::{PathRun, PathRunError};
use sim_components::trace::{Trace, TraceError, per_axis_fit};
use sim_components::{Command, DriveMode, Sim, load_config};
use sim_core::{Config, ConfigError, MachineEntry, MotorInfo, Translations};
use sim_machines::{LANGUAGES, MACHINES, find, translations};
use std::path::{Path, PathBuf};

fn texts(entry: &MachineEntry) -> Translations {
    translations("en", entry)
}

/// Python warnings on what was changed in older files read since the last call.
fn warn_upgrades(py: Python<'_>) -> PyResult<()> {
    let tr = texts(MACHINES[0]);
    for (key, detail) in sim_core::upgrade::noted() {
        let text = std::ffi::CString::new(tr.tr_arg(key, &detail)).unwrap_or_default();
        PyErr::warn(py, &py.get_type::<pyo3::exceptions::PyUserWarning>(), &text, 1)?;
    }
    Ok(())
}

fn config_error(entry: &MachineEntry, e: ConfigError) -> PyErr {
    PyValueError::new_err(texts(entry).tr_arg(e.key(), e.detail()))
}

fn machine(id: &str) -> PyResult<&'static MachineEntry> {
    find(id).ok_or_else(|| {
        PyKeyError::new_err(format!(
            "unknown machine: {id}; known: {}",
            MACHINES.iter().map(|m| m.id).collect::<Vec<_>>().join(", ")
        ))
    })
}

/// A machine's config: its default, or a config file, with values set on top as `sim-cli --set` sets them.
#[pyclass(name = "Config", module = "kinematics_sim", from_py_object)]
#[derive(Clone)]
struct PyConfig {
    entry: &'static MachineEntry,
    /// The config as read, with the parts named under `[parts]` (from the text or set since) not yet brought in.
    base: sim_core::Config,
    /// Every other value set since, in order.
    sets: Vec<(String, toml::Value)>,
    /// What runs: `base` with its parts from the catalogue, then `sets` on top, as `sim-cli` builds a config from
    /// `--config`, the part options and `--set`, whatever order they are given in.
    cfg: sim_core::Config,
    /// The text the config was read from (the machine's default where none was given) and where it came from (none:
    /// the default), for the report's sources of the values.
    text: String,
    source: Option<String>,
}

impl PyConfig {
    fn rebuild(&mut self) -> PyResult<()> {
        let mut cfg =
            sim_components::catalog::resolve(self.entry, &self.base).map_err(|e| config_error(self.entry, e))?;
        for (path, value) in &self.sets {
            sim_components::set_config(self.entry, &mut cfg, path, value.clone())
                .map_err(|e| config_error(self.entry, e))?;
        }
        let schema = sim_components::schema(self.entry, &cfg).map_err(|e| config_error(self.entry, e))?;
        cfg.check_keys(&schema, sim_components::analysis::RATINGS_BEYOND_DEFAULT)
            .map_err(|e| config_error(self.entry, e))?;
        self.cfg = cfg;
        Ok(())
    }

    /// One value set: a part into `base`, anything else onto the list. Nothing changes if the result is refused.
    fn assign(&mut self, path: &str, value: toml::Value) -> PyResult<()> {
        let mut next = self.clone();
        // A drive's installation conditions are read where its part is put in: into `base` with the parts.
        if path.starts_with("parts.") || sim_components::catalog::DRIVE_CONDITION_KEYS.contains(&path) {
            sim_components::set_config(self.entry, &mut next.base, path, value)
                .map_err(|e| config_error(self.entry, e))?;
        } else {
            // An earlier set of the same path is replaced by this one on replay: drop it, so the list (and each rebuild)
            // does not grow with every assignment. Where a later set only fits the earlier value (a key it added), the list
            // without it does not replay: then the earlier one stays.
            let mut shorter = next.clone();
            shorter.sets.retain(|(p, _)| p != path);
            shorter.sets.push((path.to_string(), value.clone()));
            if shorter.rebuild().is_ok() {
                *self = shorter;
                return Ok(());
            }
            next.sets.push((path.to_string(), value));
        }
        next.rebuild()?;
        *self = next;
        Ok(())
    }
}

#[pymethods]
impl PyConfig {
    /// The default config of `machine`, or the config in `text` (TOML), or in the file at `path`. Instead of a
    /// registered machine, `machine_file` names a machine file (docs/machine-files.md), as `sim-cli --machine-file`, and
    /// `machine_text` is the text of one (TOML), checked the same.
    #[new]
    #[pyo3(signature = (machine=None, text=None, path=None, *, machine_file=None, machine_text=None))]
    fn new(
        py: Python<'_>,
        machine: Option<&str>,
        text: Option<&str>,
        path: Option<std::path::PathBuf>,
        machine_file: Option<std::path::PathBuf>,
        machine_text: Option<String>,
    ) -> PyResult<Self> {
        let loaded = match (machine, machine_file, machine_text) {
            (Some(id), None, None) => Ok(self::machine(id)?),
            (None, Some(file), None) => sim_machines::load_file(&file),
            (None, None, Some(text)) => sim_machines::load_as("machine.toml".as_ref(), text),
            _ => return Err(PyValueError::new_err("give machine, machine_file or machine_text, one of them")),
        };
        let entry = loaded.map_err(|e| {
            let at = e.line.map_or(String::new(), |line| format!(":{line}"));
            // The core's and the components' messages; any machine brings them.
            let tr = texts(MACHINES[0]);
            PyValueError::new_err(format!("{}{at}: {}", e.file.display(), tr.tr_arg(e.error.key(), e.error.detail())))
        })?;
        let (text, source) = match (text, path) {
            (Some(_), Some(_)) => return Err(PyValueError::new_err("give text or path, not both")),
            (Some(text), None) => (Some(text.to_string()), Some("text".to_string())),
            (None, Some(path)) => (
                Some(
                    sim_core::files::read_to_string(&path)
                        .map_err(|e| PyValueError::new_err(format!("{}: {e}", path.display())))?,
                ),
                Some(path.display().to_string()),
            ),
            (None, None) => (None, None),
        };
        let named = source.clone().unwrap_or_default();
        let text = text.map(|text| sim_core::upgrade::read(sim_core::upgrade::Kind::Config, text, &named));
        warn_upgrades(py)?;
        let cfg = match &text {
            Some(text) => load_config(entry, text).map_err(|e| config_error(entry, e))?,
            None => entry.config(),
        };
        let text = text.unwrap_or_else(|| entry.default_config.to_string());
        let mut out = Self { entry, base: cfg.clone(), sets: Vec::new(), cfg, text, source };
        out.rebuild()?;
        Ok(out)
    }

    #[getter]
    fn machine(&self) -> &'static str {
        self.entry.id
    }

    /// The value at a dotted path, e.g. `cfg["payload.mass_kg"]`.
    fn __getitem__(&self, py: Python<'_>, path: &str) -> PyResult<Py<PyAny>> {
        let value = self.cfg.get(path).map_err(|_| PyKeyError::new_err(path.to_string()))?;
        from_toml(py, value)
    }

    /// Sets the value at a dotted path, e.g. `cfg["payload.mass_kg"] = 2.5`, as `sim-cli --set` does: a part named under
    /// `[parts]` comes in from the catalogue as with `--motor`, under the other values set.
    fn __setitem__(&mut self, path: &str, value: &Bound<'_, PyAny>) -> PyResult<()> {
        self.assign(path, to_toml(value)?)
    }

    /// One `path = value` assignment with the value in TOML syntax, exactly as `sim-cli --set` takes it.
    fn set(&mut self, assignment: &str) -> PyResult<()> {
        let (path, value) = assignment
            .split_once('=')
            .ok_or_else(|| config_error(self.entry, ConfigError::Parse(assignment.into())))?;
        let parsed: toml::Table = format!("v = {value}")
            .parse()
            .map_err(|_| config_error(self.entry, ConfigError::Parse(assignment.into())))?;
        self.assign(path.trim(), parsed["v"].clone())
    }

    /// A copy, for a sweep that changes it.
    fn copy(&self) -> Self {
        self.clone()
    }

    /// A copy with every value of `[bounds]` drawn at random between its bounds: another machine of the same kind, the same one for the
    /// same `seed`, its sensor noise (`drive.noise_seed`) too. For training on more than one machine; ValueError where the config does not take the draw.
    fn drawn(&self, seed: u64) -> PyResult<Self> {
        let refused = |e| config_error(self.entry, e);
        let (bounds, values) = sim_components::fault_data::drawn(self.entry, &self.cfg, 1, seed).map_err(refused)?;
        let mut out = self.clone();
        let noise = ("drive.noise_seed".to_string(), 0.0, 0.0);
        let values = values[0].iter().copied().chain([(seed % (1 << 32)) as f64]);
        for ((path, ..), value) in bounds.into_iter().chain([noise]).zip(values) {
            let whole = self.cfg.get(&path).is_ok_and(toml::Value::is_integer);
            let value = if whole { toml::Value::Integer(value.round() as i64) } else { toml::Value::Float(value) };
            out.sets.retain(|(p, _)| *p != path);
            out.sets.push((path, value));
        }
        out.rebuild()?;
        Ok(out)
    }

    /// What a result of this config is made with (docs/python.md): the program's version and commit, the SHA-256 of
    /// the config's values with the parts put in, of the catalogue and of the files the config names, the values that are
    /// estimates or placeholders, those without a stated source, and the effects switched off.
    fn made_with(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        use sim_components::provenance::{Provenance, table};
        let refused = |e| config_error(self.entry, e);
        let resolved = sim_components::catalog::resolve(self.entry, &self.cfg).map_err(refused)?;
        let made = Provenance::of(self.entry, &self.text, &self.base, &resolved).map_err(refused)?;
        from_toml(py, &toml::Value::Table(table(Some(&made), &[])))
    }

    /// The files the config names (a key ending in `_file`), as (key, name); not an empty name or one built in. They are
    /// opened when the machine is built and to say what a result was made with.
    fn named_files(&self) -> Vec<(String, String)> {
        self.cfg.named_files()
    }

    /// Every value with its dotted path.
    fn leaves(&self, py: Python<'_>) -> PyResult<Py<PyDict>> {
        let out = PyDict::new(py);
        for (path, value) in self.cfg.leaves() {
            out.set_item(path, from_toml(py, &value)?)?;
        }
        Ok(out.unbind())
    }

    /// The config as TOML, which `Config(machine, text=...)` reads back.
    fn to_toml(&self) -> PyResult<String> {
        self.cfg.to_text().map_err(|e| config_error(self.entry, e))
    }

    fn __repr__(&self) -> String {
        format!("Config('{}')", self.entry.id)
    }
}

/// Deepest nesting `to_toml` follows: a list that holds itself would otherwise overflow the stack.
const MOST_DEPTH: usize = 64;

fn to_toml(value: &Bound<'_, PyAny>) -> PyResult<toml::Value> {
    to_toml_at(value, 0)
}

fn to_toml_at(value: &Bound<'_, PyAny>, depth: usize) -> PyResult<toml::Value> {
    use toml::Value;
    if depth > MOST_DEPTH {
        return Err(PyValueError::new_err("value nested too deeply (does it contain itself?)"));
    }
    // bool before int: a Python bool is an int. The extractions take NumPy's scalars too (numpy.bool_, and integers
    // through `__index__`); a NumPy array takes none of them and becomes an array below. An integer beyond TOML's
    // 64 bits is an OverflowError, not a float that has lost its last digits.
    let integer = value.extract::<i64>();
    if let Err(e) = &integer
        && e.is_instance_of::<PyOverflowError>(value.py())
    {
        return Err(PyOverflowError::new_err(format!("{value} does not fit a 64-bit integer")));
    }
    Ok(if let Ok(b) = value.extract::<bool>() {
        Value::Boolean(b)
    } else if let Ok(i) = integer {
        Value::Integer(i)
    } else if let Ok(f) = value.extract::<f64>() {
        Value::Float(f)
    } else if let Ok(s) = value.cast::<PyString>() {
        Value::String(s.to_str()?.to_string())
    } else if let Ok(d) = value.cast::<PyDict>() {
        let mut table = toml::Table::new();
        for (k, v) in d.iter() {
            table.insert(k.extract()?, to_toml_at(&v, depth + 1)?);
        }
        Value::Table(table)
    } else {
        // Like Python's json, only what has a length: an endless iterator would never end.
        value.len().map_err(|_| PyValueError::new_err(format!("cannot make {value} a config value")))?;
        Value::Array(value.try_iter()?.map(|item| to_toml_at(&item?, depth + 1)).collect::<PyResult<_>>()?)
    })
}

fn from_toml(py: Python<'_>, value: &toml::Value) -> PyResult<Py<PyAny>> {
    use toml::Value;
    Ok(match value {
        Value::Boolean(b) => PyBool::new(py, *b).to_owned().into_any().unbind(),
        Value::Integer(i) => i.into_pyobject(py)?.into_any().unbind(),
        Value::Float(f) => f.into_pyobject(py)?.into_any().unbind(),
        Value::String(s) => s.into_pyobject(py)?.into_any().unbind(),
        Value::Datetime(d) => d.to_string().into_pyobject(py)?.into_any().unbind(),
        Value::Array(items) => {
            PyList::new(py, items.iter().map(|v| from_toml(py, v)).collect::<PyResult<Vec<_>>>()?)?.into_any().unbind()
        }
        Value::Table(table) => {
            let out = PyDict::new(py);
            for (k, v) in table {
                out.set_item(k, from_toml(py, v)?)?;
            }
            out.into_any().unbind()
        }
    })
}

/// Every machine of the registry: `[{"id": ..., "name": ...}]`, the names in `lang` ("en" or "de").
#[pyfunction]
#[pyo3(signature = (lang="en"))]
fn machines(py: Python<'_>, lang: &str) -> PyResult<Py<PyList>> {
    if !LANGUAGES.contains(&lang) {
        return Err(PyValueError::new_err(format!("unknown language: {lang}")));
    }
    let rows = PyList::empty(py);
    for m in MACHINES {
        let row = PyDict::new(py);
        row.set_item("id", m.id)?;
        row.set_item("name", translations(lang, m).tr(m.key))?;
        rows.append(row)?;
    }
    Ok(rows.unbind())
}

/// The text of a message key for the config's machine in `lang`, e.g. a verdict's label "check-<check>"; a key with no
/// text comes back as itself.
#[pyfunction]
#[pyo3(signature = (config, key, lang="en"))]
fn label(config: &PyConfig, key: &str, lang: &str) -> PyResult<String> {
    if !LANGUAGES.contains(&lang) {
        return Err(PyValueError::new_err(format!("unknown language: {lang}")));
    }
    Ok(translations(lang, config.entry).tr(key).to_string())
}

/// `Config.named_files` of the TOML text of a config or a task before it is read as one, which opens them: what its
/// `set` lines name too, and what it names as an upgrade would write it.
#[pyfunction]
fn named_files(text: &str) -> PyResult<Vec<(String, String)>> {
    use sim_core::upgrade::{Kind, upgrade};
    let named = |text: &str| -> PyResult<Vec<(String, String)>> {
        let table = text.parse().map_err(|e: toml::de::Error| PyValueError::new_err(e.message().to_string()))?;
        Ok(sim_core::config::named_files(&table, true))
    };
    let mut out = named(text)?;
    for kind in [Kind::Config, Kind::Task] {
        if let Ok(Some((upgraded, _))) = upgrade(kind, text) {
            out.extend(named(&upgraded)?);
        }
    }
    Ok(out)
}

/// Every signal of a run of this config, in the order `run` gives them: `{"id": [...], "unit": [...]}`.
#[pyfunction]
fn signals(py: Python<'_>, config: &PyConfig) -> PyResult<Py<PyDict>> {
    let sim = Sim::new(config.entry, &config.cfg).map_err(|e| config_error(config.entry, e))?;
    let (ids, units): (Vec<String>, Vec<String>) = sim.signal_infos().into_iter().map(|s| (s.id, s.unit)).unzip();
    let out = PyDict::new(py);
    out.set_item("id", ids)?;
    out.set_item("unit", units)?;
    Ok(out.unbind())
}

/// What the machine is told to do: the cycle, a move, a path (text of a path file), or poses at times (text of a
/// trajectory file); at most one.
fn motion(
    entry: &MachineEntry,
    sim: &Sim,
    cfg: &Config,
    cycle: bool,
    move_to: Option<Vec<f64>>,
    path: Option<&str>,
    path_file: Option<&str>,
    trajectory: Option<&str>,
    time_optimal: bool,
) -> Result<Option<Command>, String> {
    let given = [cycle, move_to.is_some(), path.is_some(), trajectory.is_some()].iter().filter(|g| **g).count();
    if given > 1 {
        return Err("give at most one of cycle, move_to, path, trajectory".into());
    }
    Ok(if cycle {
        Some(Command::StartCycle)
    } else if let Some(target) = move_to {
        Some(Command::MoveTo(target))
    } else {
        poses(entry, sim, cfg, path, path_file, trajectory, time_optimal)?.map(Command::Trajectory)
    })
}

fn poses(
    entry: &MachineEntry,
    sim: &Sim,
    cfg: &Config,
    path: Option<&str>,
    path_file: Option<&str>,
    trajectory: Option<&str>,
    time_optimal: bool,
) -> Result<Option<Vec<(f64, Vec<f64>)>>, String> {
    if let Some(text) = trajectory {
        return sim_components::path::parse_trajectory(text).map(Some).map_err(|line| format!("trajectory: {line}"));
    }
    let Some(text) = path else { return Ok(None) };
    let tr = texts(entry);
    let reading = sim_components::program::Reading::of(cfg).map_err(|e| tr.tr_arg(e.key(), e.detail()))?;
    let run = PathRun { file: path_file.unwrap_or("path").into(), program: text.into(), time_optimal, reading };
    sim.plan_run(&run).map(Some).map_err(|e| match e {
        // Line 0: the error is of the whole path file, not of one line.
        PathRunError::Read(e) if e.line == 0 => format!("path: {}", tr.tr_arg(e.key, &e.detail)),
        PathRunError::Read(e) => format!("path: line {}: {}", e.line, tr.tr_arg(e.key, &e.detail)),
        PathRunError::Plan(e) => tr.tr(e.key).to_string(),
    })
}

/// The longest run `run` takes: `MOST_RUN_STEPS` base steps, and 2.5e8 values sampled (2 GB of arrays). Beyond, it
/// would seem to hang or exhaust the memory.
const MAX_RUN_STEPS: f64 = sim_core::MOST_RUN_STEPS;
const MAX_RUN_VALUES: f64 = 2.5e8;

/// Simulates `time` seconds and returns every signal, sampled every `every` base steps, as
/// `{signal id: numpy array}` (the first is "time"). `disable_at` switches the drives off at that time. A pick the
/// machine refused during the run is told as a UserWarning.
#[pyfunction]
#[pyo3(signature = (config, *, cycle=false, move_to=None, path=None, path_file=None, trajectory=None, time_optimal=false, time=2.0, every=16, disable_at=None))]
#[allow(clippy::too_many_arguments)]
fn run(
    py: Python<'_>,
    config: &PyConfig,
    cycle: bool,
    move_to: Option<Vec<f64>>,
    path: Option<String>,
    path_file: Option<String>,
    trajectory: Option<String>,
    time_optimal: bool,
    time: f64,
    every: i64,
    disable_at: Option<f64>,
) -> PyResult<Py<PyDict>> {
    // `every` as i64, so that a negative one is refused with ValueError like the rest, not OverflowError.
    if !(time.is_finite() && time >= 0.0) || every < 1 || disable_at.is_some_and(|t| !(t.is_finite() && t >= 0.0)) {
        return Err(PyValueError::new_err("time and disable_at must be finite and not negative, every at least 1"));
    }
    let every = every as u64;
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let (ids, columns, refused) = py
        .detach(|| -> Result<_, String> {
            let tr = texts(entry);
            let mut sim = Sim::new(entry, &cfg).map_err(|e| tr.tr_arg(e.key(), e.detail()))?;
            if let Some(command) =
                motion(
                entry,
                &sim,
                &cfg,
                cycle,
                move_to,
                path.as_deref(),
                path_file.as_deref(),
                trajectory.as_deref(),
                time_optimal,
            )?
            {
                sim.command(command).map_err(|e| tr.tr(e.key).to_string())?;
            }
            let ids: Vec<String> = sim.signal_infos().into_iter().map(|s| s.id).collect();
            let steps = (time / sim.dt).round();
            let values = (steps / every as f64 + 1.0) * ids.len() as f64;
            if steps > MAX_RUN_STEPS || values > MAX_RUN_VALUES {
                return Err(format!(
                    "time = {time} s is {steps:.3e} base steps of {} s and {values:.3e} values; at most {MAX_RUN_STEPS:.0e} \
                     steps and {MAX_RUN_VALUES:.0e} values (raise every, or run in pieces)",
                    sim.dt
                ));
            }
            let mut columns: Vec<Vec<f64>> = vec![Vec::new(); ids.len()];
            let disable = disable_at.map(|t| (t / sim.dt).round() as u64);
            let mut sample = Vec::new();
            for step in 0..=(time / sim.dt).round() as u64 {
                if step % every == 0 {
                    sim.sample(&mut sample);
                    columns.iter_mut().zip(&sample).for_each(|(c, v)| c.push(*v));
                }
                if Some(step) == disable {
                    sim.command(Command::Disable).map_err(|e| tr.tr(e.key).to_string())?;
                }
                sim.step();
                sim.check().map_err(|e| tr.tr_arg(e.key(), e.detail()))?;
            }
            Ok((ids, columns, sim.pick_refused.map(|why| tr.tr(why).to_string())))
        })
        .map_err(PyValueError::new_err)?;
    if let Some(text) = refused {
        let text = std::ffi::CString::new(text).unwrap_or_default();
        PyErr::warn(py, &py.get_type::<pyo3::exceptions::PyUserWarning>(), &text, 1)?;
    }
    let out = PyDict::new(py);
    for (id, column) in ids.into_iter().zip(columns) {
        out.set_item(id, PyArray1::from_vec(py, column))?;
    }
    Ok(out.unbind())
}

/// The load per motor over one pass of the cycle, or over a path or trajectory, as `sim-cli analyze` gives it: a dict
/// of columns, one row per motor. `points=True` adds "points", per motor an (n, 2) array of speed (rad/s) and torque
/// (N m) at its operating points. The column names are fixed: on a linear motor "*_torque_nm" holds a force in N and
/// "peak_speed_rad_s" a speed in m/s; the columns "torque_unit" and "speed_unit" give each motor's units.
#[pyfunction]
#[pyo3(signature = (config, *, path=None, path_file=None, trajectory=None, time_optimal=false, points=false))]
fn analyze(
    py: Python<'_>,
    config: &PyConfig,
    path: Option<String>,
    path_file: Option<String>,
    trajectory: Option<String>,
    time_optimal: bool,
    points: bool,
) -> PyResult<Py<PyDict>> {
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let (motors, load) = py
        .detach(|| -> Result<(Vec<(&'static str, bool)>, CycleLoad), String> {
            let tr = texts(entry);
            let mut sim = Sim::new(entry, &cfg).map_err(|e| tr.tr_arg(e.key(), e.detail()))?;
            let motors = motor_kinds(&sim);
            let load = match poses(
                entry,
                &sim,
                &cfg,
                path.as_deref(),
                path_file.as_deref(),
                trajectory.as_deref(),
                time_optimal,
            )? {
                Some(points) => analyse_trajectory_with(&mut sim, points, false),
                None => analyse_cycle_with(&mut sim, false),
            }
            .map_err(|e| sim.told(e))
            .map_err(|e| tr.tr_arg(e.key(), e.detail()))?;
            Ok((motors, load))
        })
        .map_err(PyValueError::new_err)?;
    Ok(load_columns(py, motors, &load, points)?.unbind())
}

/// Each motor's id and whether it is linear (`Machine::motor_linear`: m/s and N instead of rad/s and N m).
fn motor_kinds(sim: &Sim) -> Vec<(&'static str, bool)> {
    sim.machine.motors().iter().enumerate().map(|(k, m)| (m.id, sim.machine.motor_linear(k))).collect()
}

/// The columns of `analyze`, one row per motor.
fn load_columns<'py>(
    py: Python<'py>,
    motors: Vec<(&'static str, bool)>,
    load: &CycleLoad,
    points: bool,
) -> PyResult<Bound<'py, PyDict>> {
    let out = PyDict::new(py);
    let column = |f: fn(&sim_components::analysis::MotorLoad) -> f64| {
        PyArray1::from_vec(py, load.motors.iter().map(f).collect())
    };
    let unit = |rotary: &'static str, linear: &'static str| {
        motors.iter().map(|m| if m.1 { linear } else { rotary }).collect::<Vec<_>>()
    };
    out.set_item("torque_unit", unit("N m", "N"))?;
    out.set_item("speed_unit", unit("rad/s", "m/s"))?;
    out.set_item("motor", motors.iter().map(|m| m.0).collect::<Vec<_>>())?;
    out.set_item("cycle_s", PyArray1::from_vec(py, vec![load.duration; load.motors.len()]))?;
    out.set_item("peak_torque_nm", column(|m| m.peak_torque))?;
    out.set_item("rms_torque_nm", column(|m| m.rms_torque))?;
    out.set_item("cubic_mean_torque_nm", column(|m| m.cubic_mean_torque))?;
    out.set_item("peak_speed_rad_s", column(|m| m.peak_speed))?;
    out.set_item("utilisation", column(|m| m.utilisation))?;
    out.set_item("thermal_utilisation", column(|m| m.thermal_utilisation))?;
    out.set_item("rms_current_a", column(|m| m.rms_current))?;
    out.set_item("peak_current_a", column(|m| m.peak_current))?;
    out.set_item("winding_rise_k", column(|m| m.winding_rise))?;
    out.set_item("energy_in_j", column(|m| m.energy_in))?;
    out.set_item("energy_regenerated_j", column(|m| m.energy_regenerated))?;
    out.set_item("peak_regenerated_power_w", column(|m| m.peak_regenerated_power))?;
    out.set_item("braking_resistor_energy_j", column(|m| m.resistor_energy))?;
    out.set_item("dc_link_peak_voltage_v", column(|m| m.peak_dc_link_voltage))?;
    let (low, high) = load.belt_tension.unwrap_or((f64::NAN, f64::NAN));
    out.set_item("belt_tension_min_n", PyArray1::from_vec(py, vec![low; load.motors.len()]))?;
    out.set_item("belt_tension_max_n", PyArray1::from_vec(py, vec![high; load.motors.len()]))?;
    for (name, value) in [
        ("path_error_peak_m", load.path_error_peak),
        ("path_error_rms_m", load.path_error_rms),
        ("tracking_error_peak_m", load.tracking_error_peak),
        ("dwell_error_peak_m", load.dwell_error_peak),
    ] {
        out.set_item(name, PyArray1::from_vec(py, vec![value; load.motors.len()]))?;
    }
    if points {
        let list = PyList::empty(py);
        for m in &load.motors {
            let rows: Vec<Vec<f64>> = m.points.iter().map(|(s, t)| vec![*s, *t]).collect();
            list.append(if rows.is_empty() {
                PyArray2::zeros(py, [0, 2], false)
            } else {
                PyArray2::from_vec2(py, &rows)?
            })?;
        }
        out.set_item("points", list)?;
    }
    Ok(out)
}

/// What is worth knowing about a path or program that reads, as `sim-cli --path` says it on its error stream: a workpiece
/// frame it names and nothing gives the place of (`program.frame_origin_m`), and of a drawing (`path_file` ending in
/// `.dxf`) its contours, the ones that do not close and what is not read.
#[pyfunction]
#[pyo3(signature = (config, path, *, path_file=None))]
fn path_notes(py: Python<'_>, config: PyRef<PyConfig>, path: &str, path_file: Option<&str>) -> PyResult<Vec<String>> {
    let entry = config.entry;
    let reading = sim_components::program::Reading::of(&config.cfg).map_err(|e| config_error(entry, e))?;
    let notes = py.detach(|| sim_components::program::notes(path_file.unwrap_or("path"), path, &reading));
    let tr = texts(entry);
    Ok(notes.iter().map(|(key, detail)| tr.tr_arg(key, detail)).collect())
}

/// The config with `path` (the text of a path file or of robot moves as CSV; with `path_file` a program by that file's
/// extension, G-code or KRL or RAPID) in place of the cycle, timed as fast as the motors allow with `time_optimal`
/// (`sim::with_path`), as `sim-cli verdicts`, `search` and `optimise --path FILE` take it. Planned once here, so that a
/// path that cannot be read or planned is said before any run. The config as it is without `path`.
fn path_instead(
    entry: &'static MachineEntry,
    cfg: sim_core::Config,
    path: Option<&str>,
    path_file: Option<&str>,
    time_optimal: bool,
) -> PyResult<sim_core::Config> {
    let Some(text) = path else { return Ok(cfg) };
    let file = path_file.unwrap_or("path");
    let cfg = sim_components::sim::with_path(&cfg, file, text, time_optimal).map_err(|e| config_error(entry, e))?;
    let sim = Sim::new(entry, &cfg).map_err(|e| config_error(entry, e))?;
    if let Some(Err(e)) = sim.plan_configured_path() {
        return Err(PyValueError::new_err(format!("path: {}", texts(entry).tr(e.key))));
    }
    Ok(cfg)
}

/// The cycle judged against the motor data and the `[ratings]` of the config, as `sim-cli verdicts` judges it: a dict
/// of columns, one row per check and motor. `bands=True` adds "low", "high" and "worst_ok" over the parameters with
/// `[bounds]`, one at a time at their bounds, or with `samples=N` N runs with all of them drawn between their bounds
/// at once (seed `seed`), which also adds "pass_share". `bands=True, worst=True` searches per check for the worst corner
/// of the bounds instead, as `sim-cli verdicts --bands --worst`: columns "check", "motor", "worst", "limit", "worst_ok",
/// "at_high_bound" and "at_low_bound" (per row the parameters at that bound there), and "runs", the cycles simulated.
/// With `path` (and `path_file`, `time_optimal`, see `path_instead`) the path's run is judged in place of the cycle.
///
/// Every table also has "unit" (of value and limit), "source" (where the limit comes from: "catalogue", "cad", "derived",
/// "fixed", "chosen", "set", "not-stated", "estimate", "placeholder"; `marks::Source`) and "note" (ids joined by ";": a life
/// above 1e6 h, a full DC link, a pass that fails within the bounds, ...; `marks::Note`). With `bands=True` also
/// "nominal" (False: only a run at a bound brought the check up; its "value" and "limit" are NaN and its "ok" says
/// nothing) and "limit_low", "limit_high" (a limit with bounds of its own). With `numerics=True` also how far the
/// numerics may have the value wrong ("numerical_error", "numerical_order", see `numerics`) and "undecided": its room to
/// the limit is smaller; without, that is not checked. `not_judged` lists the checks asked for and not judged.
#[pyfunction]
#[pyo3(signature = (config, *, bands=false, samples=None, seed=1, worst=false, path=None, path_file=None, time_optimal=false, numerics=false))]
#[allow(clippy::too_many_arguments)]
fn verdicts(
    py: Python<'_>,
    config: &PyConfig,
    bands: bool,
    samples: Option<usize>,
    seed: u64,
    worst: bool,
    path: Option<&str>,
    path_file: Option<&str>,
    time_optimal: bool,
    numerics: bool,
) -> PyResult<Py<PyDict>> {
    if numerics && worst {
        return Err(PyValueError::new_err("numerics does not go together with worst"));
    }
    if samples.is_some() && !bands {
        return Err(PyValueError::new_err("samples needs bands=True"));
    }
    if samples == Some(0) {
        return Err(PyValueError::new_err("samples must be at least 1"));
    }
    if worst && (!bands || samples.is_some()) {
        return Err(PyValueError::new_err("worst needs bands=True and no samples"));
    }
    let entry = config.entry;
    let cfg = path_instead(entry, config.cfg.clone(), path, path_file, time_optimal)?;
    if worst {
        let (motors, bounded, (found, runs), marks) = py
            .detach(|| -> Result<_, ConfigError> {
                let machine = (entry.build)(&cfg)?;
                let motors: Vec<&'static str> = machine.motors().iter().map(|m| m.id).collect();
                let bounded = bounds(&cfg)?;
                let found = sim_components::analysis::verdict_worst(entry, &cfg, &bounded)?;
                let as_bands: Vec<_> =
                    found.0.iter().map(|w| sim_components::analysis::Band::of(w.verdict.clone())).collect();
                let marks = verdict_marks(config, &cfg, &*machine, &as_bands, false)?;
                Ok((motors, bounded, found, marks))
            })
            .map_err(|e| config_error(entry, e))?;
        let at = |w: &sim_components::analysis::Worst, high: bool| -> Vec<String> {
            bounded.iter().zip(&w.high).filter(|(_, h)| **h == Some(high)).map(|(b, _)| b.0.clone()).collect()
        };
        let out = PyDict::new(py);
        out.set_item("check", found.iter().map(|w| w.verdict.check).collect::<Vec<_>>())?;
        out.set_item("motor", found.iter().map(|w| w.verdict.motor.map(|k| motors[k])).collect::<Vec<_>>())?;
        out.set_item("worst", PyArray1::from_vec(py, found.iter().map(|w| w.verdict.value).collect()))?;
        out.set_item("limit", PyArray1::from_vec(py, found.iter().map(|w| w.verdict.limit).collect()))?;
        out.set_item("worst_ok", PyArray1::from_vec(py, found.iter().map(|w| w.verdict.ok).collect()))?;
        out.set_item("at_high_bound", found.iter().map(|w| at(w, true)).collect::<Vec<_>>())?;
        out.set_item("at_low_bound", found.iter().map(|w| at(w, false)).collect::<Vec<_>>())?;
        out.set_item("runs", runs)?;
        set_marks(&out, marks)?;
        return Ok(out.unbind());
    }
    let (motors, found, marks) = py
        .detach(|| -> Result<_, ConfigError> {
            let machine = (entry.build)(&cfg)?;
            let motors: Vec<&'static str> = machine.motors().iter().map(|m| m.id).collect();
            let bounded = if bands { bounds(&cfg)? } else { Vec::new() };
            let mut found = match samples {
                Some(n) => verdict_bands_sampled(entry, &cfg, &bounded, n, seed)?,
                None => verdict_bands(entry, &cfg, &bounded)?,
            };
            if numerics {
                sim_components::numerics::study(entry, &cfg)?.mark(&mut found);
            }
            let marks = verdict_marks(config, &cfg, &*machine, &found, bands)?;
            Ok((motors, found, marks))
        })
        .map_err(|e| config_error(entry, e))?;
    let out = PyDict::new(py);
    // A row only a bound brought up has no value or limit of the config as it is.
    let nominal = |b: &sim_components::analysis::Band, x: f64| if b.nominal { x } else { f64::NAN };
    out.set_item("check", found.iter().map(|b| b.verdict.check).collect::<Vec<_>>())?;
    out.set_item("motor", found.iter().map(|b| b.verdict.motor.map(|k| motors[k])).collect::<Vec<_>>())?;
    out.set_item("value", PyArray1::from_vec(py, found.iter().map(|b| nominal(b, b.verdict.value)).collect()))?;
    out.set_item("limit", PyArray1::from_vec(py, found.iter().map(|b| nominal(b, b.verdict.limit)).collect()))?;
    out.set_item("ok", PyArray1::from_vec(py, found.iter().map(|b| b.verdict.ok).collect()))?;
    if bands {
        out.set_item("low", PyArray1::from_vec(py, found.iter().map(|b| b.low).collect()))?;
        out.set_item("high", PyArray1::from_vec(py, found.iter().map(|b| b.high).collect()))?;
        out.set_item("worst_ok", PyArray1::from_vec(py, found.iter().map(|b| b.ok).collect()))?;
        out.set_item("nominal", PyArray1::from_vec(py, found.iter().map(|b| b.nominal).collect()))?;
        out.set_item("limit_low", PyArray1::from_vec(py, found.iter().map(|b| b.limit_low).collect()))?;
        out.set_item("limit_high", PyArray1::from_vec(py, found.iter().map(|b| b.limit_high).collect()))?;
    }
    if samples.is_some() {
        out.set_item("pass_share", PyArray1::from_vec(py, found.iter().map(|b| b.share).collect()))?;
    }
    if numerics {
        let of = |b: &sim_components::analysis::Band| b.numerical;
        let error = found.iter().map(|b| of(b).map_or(f64::NAN, |n| n.error)).collect();
        let order = found.iter().map(|b| of(b).and_then(|n| n.order).unwrap_or(f64::NAN)).collect();
        let undecided = found.iter().map(|b| of(b).is_some_and(|n| n.undecided)).collect();
        out.set_item("numerical_error", PyArray1::from_vec(py, error))?;
        out.set_item("numerical_order", PyArray1::from_vec(py, order))?;
        out.set_item("undecided", PyArray1::from_vec(py, undecided))?;
    }
    set_marks(&out, marks)?;
    Ok(out.unbind())
}

/// How far the numerics may have every figure and check of the cycle (or a path) wrong (`sim_components::numerics`), as
/// `sim-cli numerics`: columns "figure", "motor" (None: the machine's), "value", "error", "sampling_error", "order" (NaN:
/// it did not close in evenly), "unit", and of a check "limit", "ok" and "undecided" (its room to the limit is smaller
/// than the error; NaN, None and None for a figure).
#[pyfunction]
#[pyo3(signature = (config, *, path=None, path_file=None, time_optimal=false))]
fn numerics(
    py: Python<'_>,
    config: &PyConfig,
    path: Option<&str>,
    path_file: Option<&str>,
    time_optimal: bool,
) -> PyResult<Py<PyDict>> {
    let entry = config.entry;
    let cfg = path_instead(entry, config.cfg.clone(), path, path_file, time_optimal)?;
    let (machine, found) = py
        .detach(|| Ok(((entry.build)(&cfg)?, sim_components::numerics::study(entry, &cfg)?)))
        .map_err(|e: ConfigError| config_error(entry, e))?;
    let figures = found.figures.iter().map(|f| {
        let unit = f.unit(f.motor.is_some_and(|k| machine.motor_linear(k))).to_string();
        (f.id, f.motor, f.value, f64::NAN, None, None, f.numerical, unit)
    });
    let checks = found.checks.iter().map(|(v, n)| {
        let unit = sim_components::marks::unit(&*machine, v);
        (v.check, v.motor, v.value, v.limit, Some(v.ok), Some(n.undecided), *n, unit)
    });
    let rows: Vec<_> = figures.chain(checks).collect();
    let out = PyDict::new(py);
    out.set_item("figure", rows.iter().map(|r| r.0).collect::<Vec<_>>())?;
    out.set_item("motor", rows.iter().map(|r| r.1.map(|k| machine.motors()[k].id)).collect::<Vec<_>>())?;
    out.set_item("value", PyArray1::from_vec(py, rows.iter().map(|r| r.2).collect()))?;
    out.set_item("limit", PyArray1::from_vec(py, rows.iter().map(|r| r.3).collect()))?;
    out.set_item("ok", rows.iter().map(|r| r.4).collect::<Vec<_>>())?;
    out.set_item("undecided", rows.iter().map(|r| r.5).collect::<Vec<_>>())?;
    out.set_item("error", PyArray1::from_vec(py, rows.iter().map(|r| r.6.error).collect()))?;
    out.set_item("numerical_method", rows.iter().map(|r| r.6.method()).collect::<Vec<_>>())?;
    out.set_item("empirical_validation", vec!["not_evaluated"; rows.len()])?;
    out.set_item("sampling_error", PyArray1::from_vec(py, rows.iter().map(|r| r.6.sampling).collect()))?;
    out.set_item("order", PyArray1::from_vec(py, rows.iter().map(|r| r.6.order.unwrap_or(f64::NAN)).collect()))?;
    out.set_item("unit", rows.into_iter().map(|r| r.7).collect::<Vec<_>>())?;
    Ok(out.unbind())
}

/// Per band its unit, the source of its limit and its notes' ids (`marks`), as `sim-cli verdicts` writes them.
type Marks = (Vec<String>, Vec<&'static str>, Vec<String>);

fn verdict_marks(
    config: &PyConfig,
    cfg: &Config,
    machine: &dyn sim_core::Machine,
    found: &[sim_components::analysis::Band],
    banded: bool,
) -> Result<Marks, ConfigError> {
    let origins = sim_components::marks::Origins::new(config.entry, &config.text, &config.base, cfg)?;
    let ids: Vec<&str> = machine.motors().iter().map(|m| m.id).collect();
    let tr = texts(config.entry);
    Ok((
        found.iter().map(|b| sim_components::marks::unit(machine, &b.verdict)).collect(),
        found.iter().map(|b| origins.verdict(&b.verdict, &ids).id()).collect(),
        found
            .iter()
            .map(|b| sim_components::marks::notes(b, banded, &tr).iter().map(|n| n.id()).collect::<Vec<_>>().join(";"))
            .collect(),
    ))
}

fn set_marks(out: &Bound<'_, PyDict>, (units, sources, notes): Marks) -> PyResult<()> {
    out.set_item("unit", units)?;
    out.set_item("source", sources)?;
    out.set_item("note", notes)
}

/// The checks the config asks for that `judged` (a dict of `verdicts`, of the same config) has no row of, and why
/// (`marks::not_judged`): a rating missing, no axis of the kind, no own parts to check, or judged by `stop` alone.
/// A dict of columns "check", "motor", "reason" (in `lang`) and "gap" (`NotJudged::is_gap`). Such a check is no pass and
/// no failure.
#[pyfunction]
#[pyo3(signature = (config, judged, *, lang="en"))]
fn not_judged(py: Python<'_>, config: &PyConfig, judged: &Bound<'_, PyDict>, lang: &str) -> PyResult<Py<PyDict>> {
    let entry = config.entry;
    let item = |key: &str| -> PyResult<Bound<'_, PyAny>> {
        judged.get_item(key)?.ok_or_else(|| PyKeyError::new_err(format!("judged has no column {key}")))
    };
    let checks: Vec<String> = item("check")?.extract()?;
    let motors: Vec<Option<String>> = item("motor")?.extract()?;
    let nominal: Vec<bool> = match judged.get_item("nominal")? {
        Some(column) => column.extract()?,
        None => vec![true; checks.len()],
    };
    let machine = (entry.build)(&config.cfg).map_err(|e| config_error(entry, e))?;
    let ids: Vec<&str> = machine.motors().iter().map(|m| m.id).collect();
    let rows = checks
        .iter()
        .zip(&motors)
        .zip(&nominal)
        .filter(|(_, n)| **n)
        .map(|((c, m), _)| (c.as_str(), m.as_deref().and_then(|m| ids.iter().position(|id| *id == m))));
    let found = sim_components::marks::not_judged(entry, &config.cfg, rows).map_err(|e| config_error(entry, e))?;
    let tr = translations(lang, entry);
    let out = PyDict::new(py);
    out.set_item("check", found.iter().map(|n| n.check).collect::<Vec<_>>())?;
    out.set_item("motor", found.iter().map(|n| n.motor.map(|k| ids[k])).collect::<Vec<_>>())?;
    out.set_item("reason", found.iter().map(|n| n.text(&tr)).collect::<Vec<_>>())?;
    out.set_item("gap", found.iter().map(|n| n.is_gap()).collect::<Vec<_>>())?;
    Ok(out.unbind())
}

/// The physical effects the config has off (`full_physics::left_out`), so left out of every result with it: a dict of columns
/// "effect", "size" and "unit" (how far it moves the tool at rest in m or rad, or its torque at the motor in N m or N; NaN and
/// "" where only a run tells: `full_physics`), "share" (of the settling tolerance, or of the motor's rated torque; else NaN)
/// and "text" (in `lang`). The largest share first.
#[pyfunction]
#[pyo3(signature = (config, *, lang="en"))]
fn left_out(py: Python<'_>, config: &PyConfig, lang: &str) -> PyResult<Py<PyDict>> {
    use sim_components::full_physics::Size;
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let found =
        py.detach(|| sim_components::full_physics::left_out(entry, &cfg)).map_err(|e| config_error(entry, e))?;
    let tr = translations(lang, entry);
    let sizes: Vec<(f64, &str, f64)> = found
        .iter()
        .map(|l| match l.size {
            None => (f64::NAN, "", f64::NAN),
            Some(Size::Tool(size, share)) => (size, "m", share.unwrap_or(f64::NAN)),
            Some(Size::Turn(size, share)) => (size, "rad", share.unwrap_or(f64::NAN)),
            Some(Size::Torque(size, linear, share)) => (size, if linear { "N" } else { "N m" }, share),
        })
        .collect();
    let out = PyDict::new(py);
    out.set_item("effect", found.iter().map(|l| l.effect).collect::<Vec<_>>())?;
    out.set_item("size", column(py, sizes.iter().map(|s| s.0)))?;
    out.set_item("unit", sizes.iter().map(|s| s.1).collect::<Vec<_>>())?;
    out.set_item("share", column(py, sizes.iter().map(|s| s.2)))?;
    out.set_item("text", found.iter().map(|l| l.text(&tr)).collect::<Vec<_>>())?;
    Ok(out.unbind())
}

/// Every motor of the catalogue on the cycle of the config, each with the drive the catalogue pairs with it, the
/// passing ones first, cheapest first, as `sim-cli search` gives them: a dict of columns, one row per candidate.
/// `series` keeps article numbers starting with it, `supply` is one of the catalogue's supplies ("230v", "400v", "s120",
/// "s210new-400v", "beckhoff-400v", ...), `vendor` keeps that maker's supplies ("all": every maker's; all of them where
/// `supply` is left out; without either the config's own `parts.motor_supply`, else "400v"), `gearboxes` names a gearbox
/// series to try as well (on a direct drive around the classic optimum ratio), and `axes=True` tries every axis of the
/// catalogue too. `motor_id` sizes one motor of a machine with several (a machine file's): each candidate becomes that
/// motor's own `[parts.ID]`, and the cost, the tightest check, the peak torque and the winding rise are that motor's
/// alone; not with `axes`. The candidates of several supplies are ranked together; the columns `vendor` and
/// `supply` say whose each is.
/// `drives` is "paired", "neighbours" (the paired drive and the next
/// size down and up) or "all"; `rank_by` orders the passing ones as `--rank-by` does ("cost", "margin", "energy",
/// "error", "thermal", "inertia", "drive", "time" or a weighted mix "cost=1,energy=0.5"); `duties` a duty mix, a list of (config,
/// weight), the first the config searched on. The columns are those of `sim-cli search`: beside the parts "rank",
/// "front", "cycle_s", "unslowed_cycle_s" (as fast as the torque allows, where a time-optimal cycle was slowed to pass;
/// else NaN), "energy_j", "thermal_utilisation", "drive_current_utilisation", "following_error_m",
/// "settling_error_m", "inertia_ratio", "failing" and "estimated" (lists), and "u_<check>" per check (NaN where a
/// candidate has no such check). With `path` (and `path_file`, `time_optimal`, see `path_instead`) each candidate runs the
/// path in place of the cycle, the duties' configs too.
#[pyfunction]
#[pyo3(signature = (config, *, supply=None, vendor=None, series="", gearboxes=None, axes=false, motor_id=None, drives="paired", rank_by="cost", duties=None, path=None, path_file=None, time_optimal=false))]
#[allow(clippy::too_many_arguments)]
fn sizing(
    py: Python<'_>,
    config: &PyConfig,
    supply: Option<&str>,
    vendor: Option<&str>,
    series: &str,
    gearboxes: Option<&str>,
    axes: bool,
    motor_id: Option<&str>,
    drives: &str,
    rank_by: &str,
    duties: Option<Vec<(PyRef<'_, PyConfig>, f64)>>,
    path: Option<&str>,
    path_file: Option<&str>,
    time_optimal: bool,
) -> PyResult<Py<PyDict>> {
    use sim_components::catalog::{Candidate, Drives, Options, Parts, search, supplies as known, vendor_of};
    use sim_components::search::{front, parse_ranking, rank_by as ranked};
    if motor_id.is_some() && axes {
        return Err(PyValueError::new_err("give motor_id or axes=True, not both"));
    }
    let entry = config.entry;
    let instead = |cfg: sim_core::Config| path_instead(entry, cfg, path, path_file, time_optimal);
    let cfg = instead(config.cfg.clone())?;
    let own = Parts::of(&cfg).map(|p| p.supply.to_string()).unwrap_or_default();
    let supplies: Vec<&str> = match (supply, vendor) {
        (None, Some(_)) => known().to_vec(),
        (supply, _) => vec![supply.or(Some(own.as_str()).filter(|s| !s.is_empty())).unwrap_or("400v")],
    };
    let maker = vendor.filter(|v| *v != "all");
    let supplies: Vec<&str> = supplies.into_iter().filter(|s| maker.is_none_or(|v| vendor_of(s) == v)).collect();
    if supplies.is_empty() || !supplies.iter().all(|s| known().contains(s)) {
        return Err(PyValueError::new_err(format!("no supply of the catalogue: {supply:?}, vendor {vendor:?}")));
    }
    let drives: Drives = drives.parse().map_err(|_| PyValueError::new_err(format!("drives: {drives}")))?;
    // No price list here: `price` would rank every candidate as unpriced, in the weight order without a word.
    let by = parse_ranking(rank_by)
        .filter(|by| by.iter().all(|(c, _)| *c != sim_components::search::Criterion::Price))
        .ok_or_else(|| PyValueError::new_err(format!("rank_by: {rank_by}")))?;
    let mix: Vec<(sim_core::Config, f64)> =
        duties.unwrap_or_default().iter().map(|(c, w)| Ok((instead(c.cfg.clone())?, *w))).collect::<PyResult<_>>()?;
    if mix.iter().any(|(_, w)| !(*w > 0.0 && w.is_finite())) {
        return Err(PyValueError::new_err("duties: weights above 0"));
    }
    let cfg = mix.first().map_or(cfg, |(first, _)| first.clone());
    let found = py
        .detach(|| {
            let wanted = |article: &str| article.starts_with(series);
            let options = Options { gearboxes, axes, motor: motor_id, drives, duties: &mix };
            search(entry, &cfg, &supplies, &wanted, &options).map(|mut found| {
                ranked(&mut found, &by);
                found
            })
        })
        .map_err(|e| config_error(entry, e))?;
    let out = PyDict::new(py);
    let numbers = |f: &dyn Fn(&Candidate) -> f64| PyArray1::from_vec(py, found.iter().map(f).collect());
    let figure =
        |f: &dyn Fn(&sim_components::search::Figures) -> f64| numbers(&|c| c.figures.as_ref().map_or(f64::NAN, f));
    out.set_item("axis", found.iter().map(|c| c.axis.clone()).collect::<Vec<_>>())?;
    out.set_item("motor", found.iter().map(|c| c.article).collect::<Vec<_>>())?;
    out.set_item("gearbox", found.iter().map(|c| c.gearbox.clone()).collect::<Vec<_>>())?;
    out.set_item("drive", found.iter().map(|c| c.drive).collect::<Vec<_>>())?;
    out.set_item(
        "vendor",
        found.iter().map(|c| if c.supply.is_empty() { "" } else { vendor_of(c.supply) }).collect::<Vec<_>>(),
    )?;
    out.set_item("supply", found.iter().map(|c| c.supply).collect::<Vec<_>>())?;
    out.set_item("mass_kg", numbers(&|c| c.mass))?;
    out.set_item("cost_kg", numbers(&|c| c.cost))?;
    out.set_item("passes", PyArray1::from_vec(py, found.iter().map(|c| c.passes()).collect()))?;
    out.set_item("tightest_check", found.iter().map(|c| c.tightest().map_or(c.refused, |t| t.0)).collect::<Vec<_>>())?;
    out.set_item("tightest_utilisation", numbers(&|c| c.tightest().map_or(f64::NAN, |t| t.1)))?;
    // Of the searched motor alone with `motor_id` (the others are the config's, alike for every candidate).
    let most = |c: &sim_components::catalog::Candidate, f: fn(&sim_components::analysis::MotorLoad) -> f64| {
        c.result.as_ref().map_or(f64::NAN, |(load, _)| {
            load.motors.iter().filter(|m| c.motor.is_empty() || m.id == c.motor).map(f).fold(0.0, f64::max)
        })
    };
    out.set_item("peak_torque_nm", numbers(&|c| most(c, |m| m.peak_torque)))?;
    // N on a machine of linear motors (the first motor's kind), else N m.
    let unit = if (entry.build)(&cfg).is_ok_and(|m| m.motor_linear(0)) { "N" } else { "N m" };
    out.set_item("torque_unit", vec![unit; found.len()])?;
    out.set_item("winding_rise_k", numbers(&|c| most(c, |m| m.winding_rise)))?;
    out.set_item("rank", PyArray1::from_vec(py, (1..=found.len()).collect()))?;
    out.set_item("front", PyArray1::from_vec(py, front(&found)))?;
    out.set_item("cycle_s", figure(&|f| f.cycle_s))?;
    out.set_item("unslowed_cycle_s", figure(&|f| f.unslowed_s.unwrap_or(f64::NAN)))?;
    out.set_item("energy_j", figure(&|f| f.energy_j))?;
    out.set_item("thermal_utilisation", figure(&|f| f.thermal))?;
    out.set_item("drive_current_utilisation", figure(&|f| f.drive_current))?;
    out.set_item("following_error_m", figure(&|f| f.following_error_m))?;
    out.set_item("settling_error_m", figure(&|f| f.settling_error_m))?;
    out.set_item("inertia_ratio", figure(&|f| f.inertia_ratio))?;
    let lists = |f: &dyn Fn(&sim_components::search::Figures) -> Vec<&'static str>| {
        found.iter().map(|c| c.figures.as_ref().map_or_else(Vec::new, f)).collect::<Vec<_>>()
    };
    out.set_item("failing", lists(&|f| f.failing.clone()))?;
    out.set_item("estimated", lists(&|f| f.estimated.clone()))?;
    let mut checks: Vec<&str> = Vec::new();
    for (check, _) in found.iter().filter_map(|c| c.figures.as_ref()).flat_map(|f| &f.checks) {
        if !checks.contains(check) {
            checks.push(check);
        }
    }
    for check in checks {
        let of =
            |f: &sim_components::search::Figures| f.checks.iter().find(|(c, _)| *c == check).map_or(f64::NAN, |c| c.1);
        out.set_item(format!("u_{check}"), figure(&of))?;
    }
    Ok(out.unbind())
}

/// Every catalogue part of a kind ("coupling", "brake", "pinion", "rack", "valve", "cup", "ejector", "bearing", "chain",
/// "scale", "cable_chain", "buffer", "screw_bearing", "rope", "pulley", "safety_device" or "safety_relay")
/// in place of the config's on its cycle, all else as it is, as `sim-cli search --part` tries them: the passing ones first,
/// the lightest at the top. Columns "part_number" (the name for `parts.<kind>`), "maker", "mass_kg", "passes",
/// "tightest_check", "tightest_utilisation", "refused" (why the machine does not take the part or cannot run with it, else
/// "") and "estimated" (lists).
#[pyfunction]
fn search_parts(py: Python<'_>, config: &PyConfig, kind: &str) -> PyResult<Py<PyDict>> {
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let found = py
        .detach(|| sim_components::catalog::search_elements(entry, &cfg, kind))
        .map_err(|e| config_error(entry, e))?;
    let out = PyDict::new(py);
    out.set_item("part_number", found.iter().map(|c| c.name.clone()).collect::<Vec<_>>())?;
    out.set_item("maker", found.iter().map(|c| c.maker).collect::<Vec<_>>())?;
    let mass = found.iter().map(|c| c.mass_kg.unwrap_or(f64::NAN)).collect();
    out.set_item("mass_kg", PyArray1::from_vec(py, mass))?;
    out.set_item("passes", PyArray1::from_vec(py, found.iter().map(|c| c.passes()).collect()))?;
    out.set_item("tightest_check", found.iter().map(|c| c.tightest().map_or("", |t| t.0)).collect::<Vec<_>>())?;
    let share = found.iter().map(|c| c.tightest().map_or(f64::NAN, |t| t.1)).collect();
    out.set_item("tightest_utilisation", PyArray1::from_vec(py, share))?;
    out.set_item("refused", found.iter().map(|c| c.refused.clone()).collect::<Vec<_>>())?;
    out.set_item("estimated", found.iter().map(|c| c.estimated.clone()).collect::<Vec<_>>())?;
    Ok(out.unbind())
}

/// The mechanical frequency response from motor `motor`'s torque to its speed, as `sim-cli sweep` gives it: columns
/// "frequency_hz", "gain_rad_s_per_nm", "phase_deg" at `count` frequencies spaced logarithmically from `from_hz` to
/// `to_hz`, with a torque amplitude of `amplitude` N m (the default as the command line's). On a linear motor the
/// amplitude is a force in N and "gain_rad_s_per_nm" is in (m/s)/N. "left_out_hz": the frequencies left out, where the
/// machine drifted to where its model has no answer or never settled (empty where none was).
#[pyfunction]
#[pyo3(signature = (config, *, motor=0, from_hz=5.0, to_hz=500.0, count=SWEEP_POINTS, amplitude=None))]
fn sweep(
    py: Python<'_>,
    config: &PyConfig,
    motor: usize,
    from_hz: f64,
    to_hz: f64,
    count: usize,
    amplitude: Option<f64>,
) -> PyResult<Py<PyDict>> {
    if !(from_hz > 0.0 && to_hz > from_hz && to_hz.is_finite()) || count < 2 {
        return Err(PyValueError::new_err("from_hz must be above 0 and below to_hz, count at least 2"));
    }
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let frequencies = log_spaced(from_hz, to_hz, count);
    let points = py
        .detach(|| -> Result<_, ConfigError> {
            let amplitude = match amplitude {
                Some(a) => a,
                None => default_sweep_amplitude(entry, &cfg)?,
            };
            frequency_sweep(entry, &cfg, motor, &frequencies, amplitude)
        })
        .map_err(|e| config_error(entry, e))?;
    let left_out: Vec<f64> = frequencies.into_iter().filter(|f| !points.iter().any(|p| p.frequency == *f)).collect();
    let out = PyDict::new(py);
    out.set_item("frequency_hz", PyArray1::from_vec(py, points.iter().map(|p| p.frequency).collect()))?;
    out.set_item("gain_rad_s_per_nm", PyArray1::from_vec(py, points.iter().map(|p| p.gain).collect()))?;
    out.set_item("phase_deg", PyArray1::from_vec(py, points.iter().map(|p| p.phase_deg).collect()))?;
    out.set_item("left_out_hz", PyArray1::from_vec(py, left_out))?;
    Ok(out.unbind())
}

/// A shorter cycle that still passes every verdict, as `sim-cli optimise` finds it (`runs` cycles at most; judged in
/// the error bands of `[bounds]` unless `nominal`, at their worst corner with `worst`): "cycle_s" and
/// "dwell_error_peak_m" and "dwell_angle_error_peak_rad" as (before, after), "runs", "changes" (columns "setting", "before", "after": the config values
/// to change, and per changed lift its height and via points), "robust" (what the bands cost, or None) and with
/// `pareto=True` "pareto", the settings no other beats in cycle time, energy and peak utilisation at once. With `path`
/// (and `path_file`, `time_optimal`, see `path_instead`) the path's time is shortened in place of the cycle's.
#[pyfunction]
#[pyo3(signature = (config, *, runs=40, nominal=false, worst=false, pareto=false, path=None, path_file=None, time_optimal=false))]
#[allow(clippy::too_many_arguments)]
fn optimise(
    py: Python<'_>,
    config: &PyConfig,
    runs: usize,
    nominal: bool,
    worst: bool,
    pareto: bool,
    path: Option<&str>,
    path_file: Option<&str>,
    time_optimal: bool,
) -> PyResult<Py<PyDict>> {
    let entry = config.entry;
    let cfg = path_instead(entry, config.cfg.clone(), path, path_file, time_optimal)?;
    let options = sim_components::analysis::OptimiseOptions { max_runs: runs, robust: !nominal, pareto, worst };
    let found = py
        .detach(|| sim_components::analysis::optimise_cycle_with(entry, &cfg, &options))
        .map_err(|e| config_error(entry, e))?;
    let out = PyDict::new(py);
    out.set_item("cycle_s", (found.before.duration, found.after.duration))?;
    out.set_item("dwell_error_peak_m", (found.before.dwell_error_peak, found.after.dwell_error_peak))?;
    out.set_item(
        "dwell_angle_error_peak_rad",
        (found.before.dwell_angle_error_peak, found.after.dwell_angle_error_peak),
    )?;
    out.set_item("runs", found.runs)?;
    // The new cycle itself is TOML; its lifts say what changed in it, as the command line writes them.
    let mut rows: Vec<(String, String, String)> =
        found.changes.iter().filter(|c| c.0 != "cycle.segment").cloned().collect();
    // A move given a way round the obstacles (`route::reroute_candidates`): its via points, as the command line writes them.
    for route in &found.routes {
        let points: Vec<String> =
            route.via.iter().map(|p| p.iter().map(|x| format!("{x:.4}")).collect::<Vec<_>>().join(" ")).collect();
        rows.push((format!("cycle.segment[{}].via_m", route.segment), String::new(), points.join("; ")));
    }
    for lift in &found.lifts {
        let [a, b, c] = lift.segments;
        rows.push((
            format!("cycle.segment[{a}-{b}-{c}].lift_m"),
            format!("{:.4}", lift.before),
            format!("{:.4}", lift.after),
        ));
        if let Some(via) = &lift.via {
            let points: Vec<String> =
                via.iter().map(|p| p.iter().map(|x| format!("{x:.4}")).collect::<Vec<_>>().join(" ")).collect();
            rows.push((format!("cycle.segment[{a}-{b}-{c}].via_m"), String::new(), points.join("; ")));
        }
    }
    let changes = PyDict::new(py);
    changes.set_item("setting", rows.iter().map(|r| r.0.clone()).collect::<Vec<_>>())?;
    changes.set_item("before", rows.iter().map(|r| r.1.clone()).collect::<Vec<_>>())?;
    changes.set_item("after", rows.iter().map(|r| r.2.clone()).collect::<Vec<_>>())?;
    out.set_item("changes", changes)?;
    match &found.robust {
        Some(r) => {
            let robust = PyDict::new(py);
            robust.set_item("judged", if r.worst { "worst" } else { "bands" })?;
            robust.set_item("fastest_cycle_s", r.nominal_duration)?;
            robust.set_item("fastest_fails", r.nominal_fails.clone())?;
            robust.set_item("steps_back", r.steps_back)?;
            robust.set_item("excused", r.excused.clone())?;
            robust.set_item("runs", r.runs)?;
            out.set_item("robust", robust)?;
        }
        None => out.set_item("robust", py.None())?,
    }
    if pareto {
        let front = PyDict::new(py);
        let column = |f: fn(&sim_components::analysis::FrontPoint) -> f64| {
            PyArray1::from_vec(py, found.front.iter().map(f).collect())
        };
        front.set_item("cycle_s", column(|p| p.duration))?;
        front.set_item("energy_j", column(|p| p.energy))?;
        front.set_item("peak_utilisation", column(|p| p.utilisation))?;
        front.set_item("velocity_factor", column(|p| p.factors[0]))?;
        front.set_item("acceleration_factor", column(|p| p.factors[1]))?;
        front.set_item("jerk_factor", column(|p| p.factors[2]))?;
        front.set_item("corner_blending", PyArray1::from_vec(py, found.front.iter().map(|p| p.blending).collect()))?;
        front.set_item("input_shaping", PyArray1::from_vec(py, found.front.iter().map(|p| p.shaping).collect()))?;
        out.set_item("pareto", front)?;
    }
    Ok(out.unbind())
}

fn read_text(path: &Path) -> Result<String, String> {
    sim_core::files::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))
}

/// A drive trace: through the mapping file `map` (a vendor export, docs/measurement-procedure.md), or without one in the
/// simulator's own columns for `motors`; with a mapping and `motors`, its motors have to be as many.
fn load_trace(tr: &Translations, path: &Path, map: Option<&Path>, motors: &[MotorInfo]) -> Result<Imported, String> {
    let traced = |e: TraceError| tr.tr_arg(e.key, &e.detail).to_string();
    let text = decode(&sim_core::files::read(path).map_err(|e| format!("{}: {e}", path.display()))?);
    match map {
        Some(map) => {
            let imported = import(&text, &Mapping::parse(&read_text(map)?).map_err(traced)?).map_err(traced)?;
            if !motors.is_empty() && imported.trace.motors.len() != motors.len() {
                let detail = format!("{} [[motor]] for {} motors", imported.trace.motors.len(), motors.len());
                return Err(tr.tr_arg("error-import-map", &detail).to_string());
            }
            Ok(imported)
        }
        None => {
            let trace = Trace::parse(&text, motors).map_err(traced)?;
            Ok(Imported {
                ids: motors.iter().map(|m| m.id.to_string()).collect(),
                torque_setpoints: vec![None; trace.motors.len()],
                trace,
                notes: Vec::new(),
            })
        }
    }
}

/// Rows of a table of quantities: name, of what, and as many numbers per row as the table has.
struct Rows<const N: usize> {
    quantity: Vec<String>,
    of: Vec<String>,
    numbers: Vec<[f64; N]>,
    /// The unit of each row's numbers, "" where none is given (`push_unit`); `fit` hands it out as "units".
    units: Vec<String>,
}

impl Rows<3> {
    /// The rows of a fit's table (`identify`'s `rows`): NaN as the config where a row has none.
    fn push_fit(&mut self, fit: Vec<sim_components::identify::FitRow>) {
        for r in fit {
            self.push_unit(r.quantity, &r.of, [r.config.unwrap_or(f64::NAN), r.fitted, r.error], r.units);
        }
    }
}

impl<const N: usize> Rows<N> {
    fn new() -> Self {
        Self { quantity: Vec::new(), of: Vec::new(), numbers: Vec::new(), units: Vec::new() }
    }
    fn push(&mut self, quantity: &str, of: &str, numbers: [f64; N]) {
        self.push_unit(quantity, of, numbers, "");
    }
    fn push_unit(&mut self, quantity: &str, of: &str, numbers: [f64; N], unit: &str) {
        self.quantity.push(quantity.into());
        self.of.push(of.into());
        self.numbers.push(numbers);
        self.units.push(unit.into());
    }
    /// The table as a dict of columns: "quantity", "of", then the numbers under `names` (NaN where a row has none).
    fn into_dict<'py>(self, py: Python<'py>, names: [&str; N]) -> PyResult<Bound<'py, PyDict>> {
        let out = PyDict::new(py);
        out.set_item("quantity", self.quantity)?;
        out.set_item("of", self.of)?;
        for (k, name) in names.iter().enumerate() {
            out.set_item(*name, PyArray1::from_vec(py, self.numbers.iter().map(|r| r[k]).collect()))?;
        }
        Ok(out)
    }
}

/// What a measurement says the config should be, as `sim-cli fit` says it: columns "quantity", "of", "config",
/// "fitted", "standard_error" (NaN where the command line leaves a cell empty), "units", the unit of each row ("" where
/// it has none; the rigid values of a rotary axis are kg m², N m s/rad, N m, N m), "advice", what to change in the
/// config, and "errors": the fits that found nothing (no resonance in the sweep, a stiffness the moves do not tell),
/// after which the command line goes on with the others and fails at the end. Their rows are missing; an empty list:
/// every fit asked for is there. What keeps any fit from starting (a config refused, a trace unreadable) raises
/// ValueError. `trace_file` (through `map_file` for a vendor export) gives the rigid values per axis, or per motor and link
/// where the motors do not turn in proportion to the axes; `stiffness=True` also the factor on the stiffness at
/// `stiffness_key` (the belts' by default) from the trace's moves; `sweep_file` (a frequency response as `sweep` writes
/// it as CSV, taken on motor `sweep_motor` with `amplitude` N m) the load's resonance on the belt.
#[pyfunction]
#[pyo3(signature = (config, *, trace_file=None, map_file=None, stiffness=false, stiffness_key=None, sweep_file=None, sweep_motor=0, amplitude=None))]
#[allow(clippy::too_many_arguments)]
fn fit(
    py: Python<'_>,
    config: &PyConfig,
    trace_file: Option<PathBuf>,
    map_file: Option<PathBuf>,
    stiffness: bool,
    stiffness_key: Option<String>,
    sweep_file: Option<PathBuf>,
    sweep_motor: usize,
    amplitude: Option<f64>,
) -> PyResult<Py<PyDict>> {
    if trace_file.is_none() && sweep_file.is_none() {
        return Err(PyValueError::new_err("give trace_file or sweep_file"));
    }
    if stiffness && trace_file.is_none() {
        return Err(PyValueError::new_err("stiffness needs trace_file"));
    }
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let (rows, advice, errors) = py
        .detach(|| -> Result<_, String> {
            let tr = texts(entry);
            let refused = |e: ConfigError| tr.tr_arg(e.key(), e.detail()).to_string();
            let traced = |e: TraceError| tr.tr_arg(e.key, &e.detail).to_string();
            let machine = (entry.build)(&cfg).map_err(refused)?;
            let (mut rows, mut advice) = (Rows::<3>::new(), Vec::new());
            let measured = match &trace_file {
                Some(path) => Some(load_trace(&tr, path, map_file.as_deref(), machine.motors())?.trace),
                None => None,
            };
            if let Some(measured) = &measured {
                if !per_axis_fit(machine.as_ref()) {
                    match fit_joints(entry, &cfg, measured).map_err(traced)? {
                        Some(fit) => {
                            rows.push_fit(fit.rows());
                            advice.extend(fit.advice().iter().map(|(key, detail)| tr.tr_arg(key, detail).to_string()));
                        }
                        None => advice.push(tr.tr("fit-joints-skipped").to_string()),
                    }
                } else {
                    for (axis, fit) in machine.axes().iter().zip(fit_rigid(entry, &cfg, measured).map_err(traced)?) {
                        let Some(fit) = fit else {
                            advice.push(tr.tr_arg("fit-axis-skipped", axis.id).to_string());
                            continue;
                        };
                        rows.push_fit(fit.rows(axis.id));
                        advice
                            .extend(fit.advice(axis.id).iter().map(|(key, detail)| tr.tr_arg(key, detail).to_string()));
                    }
                }
            }
            // A fit that finds nothing is an error beside what the others found, as the command line goes on after it.
            let mut errors = Vec::new();
            if let (true, Some(measured)) = (stiffness, &measured) {
                let key = stiffness_key.as_deref().unwrap_or(BELT_STIFFNESS_KEY);
                match fit_move_stiffness(entry, &cfg, measured, key) {
                    Ok(fit) => {
                        rows.push("stiffness_factor", key, [1.0, fit.factor, fit.error]);
                        rows.push("ringing_rms_nm", key, [f64::NAN, fit.ringing, f64::NAN]);
                        rows.push("ringing_left_rms_nm", key, [f64::NAN, fit.residual, f64::NAN]);
                        let (key, detail) = fit.advice();
                        advice.push(tr.tr_arg(key, &detail).to_string());
                    }
                    Err(e) => errors.push(traced(e)),
                }
            }
            if let Some(path) = &sweep_file {
                let measured = parse_sweep(&read_text(path)?).map_err(traced)?;
                let id = machine.motors().get(sweep_motor).ok_or(format!("sweep_motor {sweep_motor}"))?.id;
                let amplitude = match amplitude {
                    Some(a) => a,
                    None => default_sweep_amplitude(entry, &cfg).map_err(refused)?,
                };
                match fit_sweep(entry, &cfg, sweep_motor, &measured, amplitude).map_err(refused)? {
                    Some(fit) => {
                        let (config, fitted) = (fit.config, fit.fitted);
                        rows.push("resonance_hz", id, [config.frequency, fitted.frequency, fitted.frequency_error]);
                        rows.push("resonance_damping", id, [config.damping, fitted.damping, f64::NAN]);
                        let (key, detail) = fit.advice();
                        advice.push(tr.tr_arg(key, &detail).to_string());
                    }
                    None => errors.push(tr.tr("fit-no-resonance").to_string()),
                }
            }
            Ok((rows, advice, errors))
        })
        .map_err(PyValueError::new_err)?;
    let units = rows.units.clone();
    let out = rows.into_dict(py, ["config", "fitted", "standard_error"])?;
    // The unit of each row in the order of the columns ("" where it has none): kg m², N m s/rad, N m, N m on a rotary
    // axis, else kg, N s/m, N, N.
    out.set_item("units", units)?;
    out.set_item("advice", advice)?;
    out.set_item("errors", errors)?;
    Ok(out.unbind())
}

/// One motor's drive train from its own trace, with no machine config, as `sim-cli identify` gives it: columns
/// "quantity", "of", "value", "standard_error", "ci95_low", "ci95_high" (NaN for a fit quality, which has no error),
/// "notes" (what the trace could not tell) and "overlay" ({"time": ..., measured and modelled signals}). Without
/// `map_file` the trace is in the simulator's columns of `config`'s machine. `motor` picks the motor; `from_hz` and
/// `to_hz` also fit the two-mass model to the frequency response from the trace, `sweep_file` to a measured one;
/// `step_from` (and `step_to`) fits the ringing of the speed after a torque step, and with `motor_inertia` (kg m²) the
/// two-mass model from it. "errors" lists the fits that found nothing (no response, no two-mass model, no ringing),
/// whose rows are missing, as `fit` has it.
#[pyfunction]
#[pyo3(signature = (*, trace_file=None, map_file=None, config=None, motor=0, from_hz=None, to_hz=None, step_from=None, step_to=None, motor_inertia=None, sweep_file=None))]
#[allow(clippy::too_many_arguments)]
fn identify(
    py: Python<'_>,
    trace_file: Option<PathBuf>,
    map_file: Option<PathBuf>,
    config: Option<PyConfig>,
    motor: usize,
    from_hz: Option<f64>,
    to_hz: Option<f64>,
    step_from: Option<f64>,
    step_to: Option<f64>,
    motor_inertia: Option<f64>,
    sweep_file: Option<PathBuf>,
) -> PyResult<Py<PyDict>> {
    if trace_file.is_none() && sweep_file.is_none() {
        return Err(PyValueError::new_err("give trace_file or sweep_file"));
    }
    if trace_file.is_some() && map_file.is_none() && config.is_none() {
        return Err(PyValueError::new_err(
            "a trace without map_file is in the columns of config's machine: give config",
        ));
    }
    if from_hz.is_some() != to_hz.is_some() || from_hz.zip(to_hz).is_some_and(|(f, t)| !(f > 0.0 && t > f)) {
        return Err(PyValueError::new_err("give from_hz and to_hz together, 0 < from_hz < to_hz"));
    }
    let entry = config.as_ref().map_or(MACHINES[0], |c| c.entry);
    let (rows, notes, overlay, errors) = py
        .detach(|| -> Result<_, String> {
            let tr = texts(entry);
            let (mut rows, mut notes, mut errors) = (Rows::<4>::new(), Vec::new(), Vec::new());
            let estimate = |rows: &mut Rows<4>, name: &str, of: &str, e: Estimate| {
                let (low, high) = e.interval();
                rows.push(name, of, [e.value, e.error, low, high]);
            };
            let two_mass_rows = |rows: &mut Rows<4>, of: &str, m: &TwoMass| {
                for (name, e) in [
                    ("total_inertia_kg_m2", m.total_inertia),
                    ("motor_side_inertia_kg_m2", m.motor_inertia),
                    ("load_side_inertia_kg_m2", m.load_inertia),
                    ("stiffness_nm_rad", m.stiffness),
                    ("damping_nm_s_rad", m.damping),
                    ("resonance_hz", m.resonance),
                    ("anti_resonance_hz", m.anti_resonance),
                ] {
                    estimate(rows, name, of, e);
                }
            };
            let mut overlay: Vec<(String, Vec<f64>)> = Vec::new();
            if let Some(path) = &trace_file {
                let motors = match (&map_file, &config) {
                    (None, Some(c)) => (c.entry.build)(&c.cfg)
                        .map_err(|e| tr.tr_arg(e.key(), e.detail()).to_string())?
                        .motors()
                        .to_vec(),
                    _ => Vec::new(),
                };
                let imported = load_trace(&tr, path, map_file.as_deref(), &motors)?;
                let (Some(m), Some(id)) = (imported.trace.motors.get(motor), imported.ids.get(motor)) else {
                    return Err(format!("motor {motor}: the trace has {}", imported.trace.motors.len()));
                };
                let t = &imported.trace.time;
                overlay.push(("time".into(), t.clone()));
                let found = Identified::of(t, m, imported.torque_setpoints[motor].as_deref());
                for (name, e) in found.estimates() {
                    estimate(&mut rows, name, id, e);
                }
                for (name, value) in found.qualities() {
                    rows.push(name, id, [value, f64::NAN, f64::NAN, f64::NAN]);
                }
                if found.friction.is_none() {
                    notes.push(tr.tr_arg("error-identify-friction", id).to_string());
                }
                if found.position_loop.is_none()
                    || (imported.torque_setpoints[motor].is_some() && found.current_loop.is_none())
                {
                    notes.push(tr.tr_arg("error-identify-lag", id).to_string());
                }
                if let Some(f) = &found.friction {
                    overlay.push(("torque_measured".into(), m.torque.clone()));
                    overlay.push(("torque_model".into(), f.model.clone()));
                }
                for (name, lag, output) in [
                    ("current_loop", &found.current_loop, &m.torque),
                    ("position_loop", &found.position_loop, &m.angle),
                ] {
                    if let Some(l) = lag {
                        overlay.push((format!("{name}_measured"), output.clone()));
                        overlay.push((format!("{name}_model"), l.model.clone()));
                    }
                }
                if let (Some(from), Some(to)) = (from_hz, to_hz) {
                    match frequency_response(t, &m.torque, &m.speed, &log_spaced(from, to, SWEEP_POINTS)) {
                        Some(response) => {
                            let coherence = response.iter().map(|(_, c)| *c).fold(1.0, f64::min);
                            rows.push("response_lowest_coherence", id, [coherence, f64::NAN, f64::NAN, f64::NAN]);
                            let points: Vec<_> = response.into_iter().map(|(p, _)| p).collect();
                            match two_mass(&points) {
                                Some(model) => two_mass_rows(&mut rows, id, &model),
                                None => errors.push(tr.tr("error-identify-two-mass").to_string()),
                            }
                        }
                        None => errors.push(tr.tr("error-identify-response").to_string()),
                    }
                }
                if let Some(from) = step_from {
                    match ringing(t, &m.speed, from, step_to.unwrap_or(t.last().copied().unwrap_or_default())) {
                        Some(r) => {
                            estimate(&mut rows, "ringing_frequency_hz", id, r.frequency);
                            estimate(&mut rows, "ringing_damping_ratio", id, r.damping_ratio);
                            rows.push("ringing_fit_percent", id, [r.quality.fit_percent, f64::NAN, f64::NAN, f64::NAN]);
                            if let (Some(inertia), Some(total)) =
                                (motor_inertia, found.friction.as_ref().map(|f| f.inertia))
                            {
                                let model = two_mass_from_ringing(&r, total, Estimate { value: inertia, error: 0.0 });
                                two_mass_rows(&mut rows, id, &model);
                            }
                        }
                        None => errors.push(tr.tr("error-identify-ringing").to_string()),
                    }
                }
            }
            if let Some(path) = &sweep_file {
                let points = parse_sweep(&read_text(path)?).map_err(|e| tr.tr_arg(e.key, &e.detail).to_string())?;
                match two_mass(&points) {
                    Some(model) => two_mass_rows(&mut rows, "sweep", &model),
                    None => errors.push(tr.tr("error-identify-two-mass").to_string()),
                }
            }
            Ok((rows, notes, overlay, errors))
        })
        .map_err(PyValueError::new_err)?;
    let out = rows.into_dict(py, ["value", "standard_error", "ci95_low", "ci95_high"])?;
    out.set_item("notes", notes)?;
    out.set_item("errors", errors)?;
    let signals = PyDict::new(py);
    for (name, values) in overlay {
        signals.set_item(name, PyArray1::from_vec(py, values))?;
    }
    out.set_item("overlay", signals)?;
    Ok(out.unbind())
}

/// The machine of the config, built: refused as ValueError.
fn built(config: &PyConfig) -> PyResult<Box<dyn sim_core::Machine>> {
    (config.entry.build)(&config.cfg).map_err(|e| config_error(config.entry, e))
}

/// `axis_index` checked against the machine's axes, as `sim-cli --axis-index` checks it.
fn axis(config: &PyConfig, axis_index: usize) -> PyResult<usize> {
    let count = built(config)?.axes().len();
    if axis_index < count {
        Ok(axis_index)
    } else {
        Err(PyValueError::new_err(format!("axis_index {axis_index}: the machine has {count} axes")))
    }
}

fn column<'py>(py: Python<'py>, values: impl Iterator<Item = f64>) -> Bound<'py, PyArray1<f64>> {
    PyArray1::from_vec(py, values.collect())
}

/// The answer of axis `axis_index` to a step of `size` (m or rad) of its position setpoint, over `time` seconds, as
/// `sim-cli step` gives it: columns "time_s", "setpoint", "response" (the tool position relative to where it was),
/// with "rise_time_s", "overshoot" and "settling_time_s" as numbers.
#[pyfunction]
#[pyo3(signature = (config, *, axis_index=0, size=0.001, time=0.5))]
fn step(py: Python<'_>, config: &PyConfig, axis_index: usize, size: f64, time: f64) -> PyResult<Py<PyDict>> {
    if !(size.is_finite() && size != 0.0 && time.is_finite() && time > 0.0) {
        return Err(PyValueError::new_err("size must be finite and not 0, time finite and above 0"));
    }
    let (entry, cfg, i) = (config.entry, config.cfg.clone(), axis(config, axis_index)?);
    let r = py
        .detach(|| sim_components::analysis::step_response(entry, &cfg, i, size, time))
        .map_err(|e| config_error(entry, e))?;
    let out = PyDict::new(py);
    out.set_item("time_s", column(py, r.trace.iter().map(|p| p.0)))?;
    out.set_item("setpoint", column(py, r.trace.iter().map(|_| r.size)))?;
    out.set_item("response", column(py, r.trace.iter().map(|p| p.1)))?;
    out.set_item("rise_time_s", r.rise_time)?;
    out.set_item("overshoot", r.overshoot)?;
    out.set_item("settling_time_s", r.settling_time)?;
    Ok(out.unbind())
}

/// The closed-loop frequency response of the position loop of axis `axis_index`, as `sim-cli bode` gives it: columns
/// "frequency_hz", "gain", "gain_db", "phase_deg" at `count` frequencies from `from_hz` to `to_hz`, spaced
/// logarithmically, with a setpoint amplitude of `amplitude` (m or rad).
#[pyfunction]
#[pyo3(signature = (config, *, axis_index=0, from_hz=1.0, to_hz=200.0, count=40, amplitude=0.0005))]
fn bode(
    py: Python<'_>,
    config: &PyConfig,
    axis_index: usize,
    from_hz: f64,
    to_hz: f64,
    count: usize,
    amplitude: f64,
) -> PyResult<Py<PyDict>> {
    if !(from_hz > 0.0 && to_hz > from_hz && to_hz.is_finite()) || count < 2 || !amplitude.is_finite() {
        return Err(PyValueError::new_err("from_hz must be above 0 and below to_hz, count at least 2"));
    }
    let (entry, cfg, i) = (config.entry, config.cfg.clone(), axis(config, axis_index)?);
    let points = py
        .detach(|| {
            sim_components::analysis::closed_loop_response(
                entry,
                &cfg,
                i,
                &log_spaced(from_hz, to_hz, count),
                amplitude,
            )
        })
        .map_err(|e| config_error(entry, e))?;
    let out = PyDict::new(py);
    out.set_item("frequency_hz", column(py, points.iter().map(|p| p.frequency)))?;
    out.set_item("gain", column(py, points.iter().map(|p| p.gain)))?;
    out.set_item("gain_db", column(py, points.iter().map(|p| 20.0 * p.gain.log10())))?;
    out.set_item("phase_deg", column(py, points.iter().map(|p| p.phase_deg)))?;
    Ok(out.unbind())
}

/// One row per axis with what its step response (a step of `size`) and its closed-loop frequency response (setpoint
/// amplitude `amplitude`) say, as `sim-cli tuning` gives it: columns "axis", "rise_time_s", "overshoot",
/// "settling_time_s", "bandwidth_hz" (NaN where the response stays above -3 dB up to 200 Hz).
#[pyfunction]
#[pyo3(signature = (config, *, size=0.001, amplitude=0.0005))]
fn tuning(py: Python<'_>, config: &PyConfig, size: f64, amplitude: f64) -> PyResult<Py<PyDict>> {
    use sim_components::analysis::{bandwidth, closed_loop_response, step_response};
    if !(size.is_finite() && size != 0.0 && amplitude.is_finite()) {
        return Err(PyValueError::new_err("size must be finite and not 0, amplitude finite"));
    }
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let axes: Vec<&'static str> = built(config)?.axes().iter().map(|a| a.id).collect();
    let rows = py
        .detach(|| -> Result<Vec<[f64; 4]>, ConfigError> {
            // As the command line: a batch of frequencies per processor, lowest first, up to the batch with the
            // first point below -3 dB.
            let batch = std::thread::available_parallelism().map_or(1, |n| n.get());
            let mut rows = Vec::new();
            for i in 0..axes.len() {
                let step = step_response(entry, &cfg, i, size, 0.5)?;
                let mut response = Vec::new();
                for frequencies in log_spaced(1.0, 200.0, 30).chunks(batch) {
                    response.extend(closed_loop_response(entry, &cfg, i, frequencies, amplitude)?);
                    if bandwidth(&response).is_some() {
                        break;
                    }
                }
                let band = bandwidth(&response).unwrap_or(f64::NAN);
                rows.push([step.rise_time, step.overshoot, step.settling_time, band]);
            }
            Ok(rows)
        })
        .map_err(|e| config_error(entry, e))?;
    let out = PyDict::new(py);
    out.set_item("axis", axes)?;
    for (k, name) in ["rise_time_s", "overshoot", "settling_time_s", "bandwidth_hz"].iter().enumerate() {
        out.set_item(*name, column(py, rows.iter().map(|r| r[k])))?;
    }
    Ok(out.unbind())
}

/// Per motor the stability margins of its velocity loop, as `sim-cli margins` gives them: columns "run" ("" for the
/// config as it is, "start.pose=[x y ...]" at each other pose the cycle stops at, and with `bands=True` "path=value"
/// for each value of `[bounds]` at its low and its high bound), "motor", "crossover_hz",
/// "phase_margin_deg", "gain_margin_db", "peak_sensitivity", "peak_frequency_hz" and "ok" (false: the loop is unstable
/// or its measurement not valid). Crossover and phase margin are NaN where the loop has no gain crossover in the band
/// (not measurable; "ok" is then the gain margin's alone), the CLI's empty cell.
#[pyfunction]
#[pyo3(signature = (config, *, bands=false, all_poses=false))]
fn margins(py: Python<'_>, config: &PyConfig, bands: bool, all_poses: bool) -> PyResult<Py<PyDict>> {
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let motors: Vec<&'static str> = built(config)?.motors().iter().map(|m| m.id).collect();
    let runs = py
        .detach(|| {
            if all_poses {
                return sim_components::analysis::margin_sweep(entry, &cfg, &bounds(&cfg)?);
            }
            let bounded = if bands { bounds(&cfg)? } else { Vec::new() };
            sim_components::analysis::velocity_loop_margins(entry, &cfg, &bounded)
        })
        .map_err(|e| config_error(entry, e))?;
    let rows: Vec<(&str, &str, &sim_components::analysis::LoopMargins)> = runs
        .iter()
        .flat_map(|(run, margins)| motors.iter().zip(margins).map(move |(motor, m)| (run.as_str(), *motor, m)))
        .collect();
    let out = PyDict::new(py);
    out.set_item("run", rows.iter().map(|r| r.0).collect::<Vec<_>>())?;
    out.set_item("motor", rows.iter().map(|r| r.1).collect::<Vec<_>>())?;
    out.set_item("crossover_hz", column(py, rows.iter().map(|r| r.2.crossover_hz)))?;
    out.set_item("phase_margin_deg", column(py, rows.iter().map(|r| r.2.phase_margin_deg)))?;
    out.set_item("gain_margin_db", column(py, rows.iter().map(|r| r.2.gain_margin_db)))?;
    out.set_item("peak_sensitivity", column(py, rows.iter().map(|r| r.2.peak_sensitivity)))?;
    out.set_item("peak_frequency_hz", column(py, rows.iter().map(|r| r.2.peak_frequency_hz)))?;
    out.set_item("stable", PyArray1::from_vec(py, rows.iter().map(|r| r.2.stable()).collect()))?;
    let targets = sim_components::tune::Targets::default();
    let ok = rows.iter().map(|r| if all_poses { r.2.meets_targets(&targets) } else { r.2.stable() });
    out.set_item("ok", PyArray1::from_vec(py, ok.collect()))?;
    Ok(out.unbind())
}

/// The static positioning accuracy and repeatability (`sim_components::accuracy::study`), as `sim-cli accuracy` gives
/// it: `points` targets per axis, each approached `repeats` times from each side, resting `dwell` seconds. Per axis and
/// target the columns "axis", "target", "mean_up", "mean_down", "std_up", "std_down"; per axis "summary", a dict of
/// columns "axis", "reversal", "repeatability", "systematic", "mean_range", "accuracy" (ISO 230-2: B, R, E, M, A) and
/// "repeatability_low" and "repeatability_high", between which R lies with 95 % confidence for this many repeats (as
/// "tool_repeatability_interval" at the tool); at the tool "tool_accuracy", "tool_repeatability", "tool_direction_variation" (ISO 9283: AP, RP, vAP); and "verdicts", a
/// dict of columns "check", "value", "limit", "ok" for the ratings the config has. With `bands` runs over what is
/// uncertain, or with `report`, also "findings": the same figures as rows, as `safety` gives them.
#[pyfunction]
#[pyo3(signature = (config, *, points=5, repeats=5, dwell=0.3, bands=0, seed=1, report=None, lang="en"))]
fn accuracy(
    py: Python<'_>,
    config: &PyConfig,
    points: usize,
    repeats: usize,
    dwell: f64,
    bands: usize,
    seed: u64,
    report: Option<&str>,
    lang: &str,
) -> PyResult<Py<PyDict>> {
    if points < 2 || repeats < 2 || !(dwell > 0.0 && dwell.is_finite()) {
        return Err(PyValueError::new_err("points and repeats must be at least 2 and dwell above 0"));
    }
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let axes: Vec<&'static str> = built(config)?.axes().iter().map(|a| a.id).collect();
    let settings = sim_components::accuracy::Settings { points, repeats, dwell_s: dwell };
    let study =
        py.detach(|| sim_components::accuracy::study(entry, &cfg, settings)).map_err(|e| config_error(entry, e))?;
    let rows: Vec<(usize, usize, &sim_components::accuracy::AxisResult)> =
        study.axes.iter().flat_map(|r| (0..r.targets.len()).map(move |j| (r.axis, j, r))).collect();
    let out = PyDict::new(py);
    out.set_item("axis", rows.iter().map(|r| axes[r.0]).collect::<Vec<_>>())?;
    out.set_item("target", column(py, rows.iter().map(|r| r.2.targets[r.1])))?;
    out.set_item("mean_up", column(py, rows.iter().map(|r| r.2.mean_up[r.1])))?;
    out.set_item("mean_down", column(py, rows.iter().map(|r| r.2.mean_down[r.1])))?;
    out.set_item("std_up", column(py, rows.iter().map(|r| r.2.std_up[r.1])))?;
    out.set_item("std_down", column(py, rows.iter().map(|r| r.2.std_down[r.1])))?;
    let summary = PyDict::new(py);
    summary.set_item("axis", study.axes.iter().map(|r| axes[r.axis]).collect::<Vec<_>>())?;
    summary.set_item("reversal", column(py, study.axes.iter().map(|r| r.reversal)))?;
    summary.set_item("repeatability", column(py, study.axes.iter().map(|r| r.repeatability)))?;
    for (k, name) in ["repeatability_low", "repeatability_high"].into_iter().enumerate() {
        summary.set_item(name, column(py, study.axes.iter().map(|r| r.repeatability_interval[k])))?;
    }
    summary.set_item("systematic", column(py, study.axes.iter().map(|r| r.systematic)))?;
    summary.set_item("mean_range", column(py, study.axes.iter().map(|r| r.mean_range)))?;
    summary.set_item("accuracy", column(py, study.axes.iter().map(|r| r.accuracy)))?;
    out.set_item("summary", summary)?;
    out.set_item("tool_accuracy", study.tool.accuracy)?;
    out.set_item("tool_repeatability", study.tool.repeatability)?;
    out.set_item("tool_repeatability_interval", study.tool.repeatability_interval.to_vec())?;
    out.set_item("tool_direction_variation", study.tool.direction_variation)?;
    let verdicts = PyDict::new(py);
    verdicts.set_item("check", study.verdicts.iter().map(|v| v.check).collect::<Vec<_>>())?;
    verdicts.set_item("value", column(py, study.verdicts.iter().map(|v| v.value)))?;
    verdicts.set_item("limit", column(py, study.verdicts.iter().map(|v| v.limit)))?;
    verdicts.set_item("ok", PyArray1::from_vec(py, study.verdicts.iter().map(|v| v.ok).collect()))?;
    out.set_item("verdicts", verdicts)?;
    if bands > 0 || report.is_some() {
        use sim_components::practice::{How, Study};
        let how = How { samples: bands, seed, ..How::default() };
        out.set_item("findings", practice::studied(py, config, Study::Accuracy(settings), how, report, lang)?)?;
    }
    Ok(out.unbind())
}

/// The modes the machine reports over the stroke of axis `axis_index` at `points` places, the other axes at the start
/// pose, as `sim-cli modes` gives them: "position", then per mode, lowest first, "mode<i>_hz" and "mode<i>_damping"
/// (NaN where a place does not have it), and where the small-amplitude modes differ (a gearbox's hysteresis) also
/// "mode<i>_small_hz".
#[pyfunction]
#[pyo3(signature = (config, *, axis_index=0, points=21))]
fn modes(py: Python<'_>, config: &PyConfig, axis_index: usize, points: usize) -> PyResult<Py<PyDict>> {
    if points < 2 {
        return Err(PyValueError::new_err("points must be at least 2"));
    }
    let (entry, cfg, i) = (config.entry, config.cfg.clone(), axis(config, axis_index)?);
    let rows = py
        .detach(|| -> Result<_, ConfigError> {
            let (sim, pose) = (Sim::new(entry, &cfg)?, cfg.f64s("start.pose")?);
            let mut rows = sim_components::analysis::modes_along(sim.machine.as_ref(), &pose, i, points);
            let mut small = sim_components::analysis::small_amplitude_along(sim.machine.as_ref(), &pose, i, &rows);
            let attached = sim_components::attachment_modes(
                &sim_components::catalog::resolve(entry, &cfg)?,
                sim.machine.as_ref(),
            )?;
            let places = rows.iter_mut().map(|r| &mut r.1).chain(small.iter_mut().flatten());
            sim_components::join_modes(&attached, places);
            Ok((rows, small))
        })
        .map_err(|e| config_error(entry, e))?;
    let (rows, small) = rows;
    let count = rows.iter().map(|(_, modes)| modes.len()).max().unwrap_or(0);
    let out = PyDict::new(py);
    out.set_item("position", column(py, rows.iter().map(|r| r.0)))?;
    for k in 0..count {
        let at = |f: fn(&sim_core::Mode) -> f64| column(py, rows.iter().map(move |r| r.1.get(k).map_or(f64::NAN, f)));
        out.set_item(format!("mode{}_hz", k + 1), at(|m| m.hz))?;
        out.set_item(format!("mode{}_damping", k + 1), at(|m| m.damping))?;
        if let Some(small) = &small {
            let hz = column(py, small.iter().map(|s| s.get(k).map_or(f64::NAN, |m| m.hz)));
            out.set_item(format!("mode{}_small_hz", k + 1), hz)?;
        }
    }
    Ok(out.unbind())
}

/// The global sensitivity of the cycle's results to the values of `[bounds]`, all moving at once, as `sim-cli sensitivity
/// --method` gives it (`sim_components::sensitivity`): columns "result", "rank", "parameter", and for "morris" "mu_star",
/// "mu", "sigma", for "sobol" "first", "first_low", "first_high", "total", "total_low", "total_high". `samples`: Morris
/// trajectories (10 by default) or Sobol base rows (64). `groups` limits the bounds to those config tables, `results` the
/// rows to those results.
#[pyfunction]
#[pyo3(signature = (config, *, method="morris", samples=None, seed=1, groups=None, results=None))]
fn global_sensitivity(
    py: Python<'_>,
    config: &PyConfig,
    method: &str,
    samples: Option<usize>,
    seed: u64,
    groups: Option<Vec<String>>,
    results: Option<Vec<String>>,
) -> PyResult<Py<PyDict>> {
    use sim_components::sensitivity::{morris, sobol};
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let (groups, wanted) = (groups.unwrap_or_default(), results.unwrap_or_default());
    let bounded = |cfg: &Config| -> Result<Vec<(String, f64, f64)>, ConfigError> {
        let mut b = bounds(cfg)?;
        b.retain(|(path, ..)| groups.is_empty() || groups.iter().any(|g| path.split('.').next() == Some(g.as_str())));
        Ok(b)
    };
    // Per result its rows: parameter and the method's figures in the order of `names`.
    let (names, rankings): (&[&str], Vec<(String, Vec<(String, Vec<f64>)>)>) = match method {
        "morris" => {
            let r = py
                .detach(|| morris(entry, &cfg, &bounded(&cfg)?, samples.unwrap_or(10), seed))
                .map_err(|e| config_error(entry, e))?;
            let rows = r.into_iter().map(|k| {
                (k.result, k.rows.into_iter().map(|w| (w.parameter, vec![w.mu_star, w.mu, w.sigma])).collect())
            });
            (&["mu_star", "mu", "sigma"], rows.collect())
        }
        "sobol" => {
            let r = py
                .detach(|| sobol(entry, &cfg, &bounded(&cfg)?, samples.unwrap_or(64), seed))
                .map_err(|e| config_error(entry, e))?;
            let rows = r.into_iter().map(|k| {
                let figures = |w: &sim_components::sensitivity::SobolRow| {
                    vec![w.first, w.first_ci.0, w.first_ci.1, w.total, w.total_ci.0, w.total_ci.1]
                };
                (k.result, k.rows.iter().map(|w| (w.parameter.clone(), figures(w))).collect())
            });
            (&["first", "first_low", "first_high", "total", "total_low", "total_high"], rows.collect())
        }
        _ => return Err(PyValueError::new_err(format!("method must be \"morris\" or \"sobol\", not {method:?}"))),
    };
    if let Some(missing) = wanted.iter().find(|w| !rankings.iter().any(|(result, _)| result == *w)) {
        return Err(PyValueError::new_err(format!("no result {missing:?}")));
    }
    let rows: Vec<(&str, usize, &str, &[f64])> = rankings
        .iter()
        .filter(|(result, _)| wanted.is_empty() || wanted.contains(result))
        .flat_map(|(result, rows)| {
            rows.iter().enumerate().map(move |(k, (p, f))| (result.as_str(), k + 1, p.as_str(), f.as_slice()))
        })
        .collect();
    let out = PyDict::new(py);
    out.set_item("result", rows.iter().map(|r| r.0).collect::<Vec<_>>())?;
    out.set_item("rank", rows.iter().map(|r| r.1).collect::<Vec<_>>())?;
    out.set_item("parameter", rows.iter().map(|r| r.2).collect::<Vec<_>>())?;
    for (k, name) in names.iter().enumerate() {
        out.set_item(*name, column(py, rows.iter().map(|r| r.3[k])))?;
    }
    Ok(out.unbind())
}

/// The cycle with each parameter at its low and at its high bound of the config, or `delta` lower and higher where it
/// has none, one at a time, strongest first, as `sim-cli sensitivity` gives it: columns "parameter", "value", "low",
/// "high", the relative changes "peak_torque_low", "peak_torque_high", "rms_torque_low", "rms_torque_high",
/// "cycle_time_low", "cycle_time_high", and "belt_tension_min_low_n", "belt_tension_min_high_n". `groups` limits it to
/// those config tables; without it every table of machine and motor data is varied.
#[pyfunction]
#[pyo3(signature = (config, *, delta=0.2, groups=None))]
fn sensitivity(py: Python<'_>, config: &PyConfig, delta: f64, groups: Option<Vec<String>>) -> PyResult<Py<PyDict>> {
    if !(delta.is_finite() && delta > 0.0) {
        return Err(PyValueError::new_err("delta must be finite and above 0"));
    }
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let groups = groups.unwrap_or_default();
    // As the command line: timing, switches, limits, gains and the cycle are choices, not uncertain machine data.
    let fixed = ["sim", "effects", "drive", "profile", "start", "axis", "temperature"];
    let paths: Vec<String> = cfg
        .leaves()
        .into_iter()
        .map(|(path, _)| path)
        .filter(|path| path.contains('.'))
        .filter(|path| {
            let group = path.split('.').next().unwrap_or("");
            if groups.is_empty() { !fixed.contains(&group) } else { groups.iter().any(|g| g == group) }
        })
        .collect();
    let (nominal, mut rows) = py
        .detach(|| sim_components::analysis::sensitivity(entry, &cfg, &paths, delta))
        .map_err(|e| config_error(entry, e))?;
    rows.sort_by(|a, b| b.strength(&nominal).total_cmp(&a.strength(&nominal)));
    let changes: Vec<[f64; 6]> = rows.iter().map(|r| r.changes(&nominal)).collect();
    let slack = |load: &CycleLoad| load.belt_tension.map_or(0.0, |t| t.0);
    let out = PyDict::new(py);
    out.set_item("parameter", rows.iter().map(|r| r.path.clone()).collect::<Vec<_>>())?;
    out.set_item("value", column(py, rows.iter().map(|r| r.value)))?;
    out.set_item("low", column(py, rows.iter().map(|r| r.bounds.0)))?;
    out.set_item("high", column(py, rows.iter().map(|r| r.bounds.1)))?;
    let names = ["peak_torque_low", "peak_torque_high", "rms_torque_low", "rms_torque_high", "cycle_time_low"];
    for (k, name) in names.iter().chain(&["cycle_time_high"]).enumerate() {
        out.set_item(*name, column(py, changes.iter().map(|c| c[k])))?;
    }
    out.set_item("belt_tension_min_low_n", column(py, rows.iter().map(|r| slack(&r.low))))?;
    out.set_item("belt_tension_min_high_n", column(py, rows.iter().map(|r| slack(&r.high))))?;
    Ok(out.unbind())
}

/// The position setpoints of a drive trace run through the simulator, as `sim-cli replay` runs them: per motor how far
/// simulated torque and following error are from the measured ones (columns "motor", "torque_rms_nm",
/// "torque_peak_nm", "following_error_rms_rad", "following_error_peak_rad" for rotary motors,
/// "force_rms_n", "force_peak_n", "following_error_rms_m", "following_error_peak_m" for linear motors).
/// On mixed machines both sets are present with NaN where inapplicable. The result also includes
/// "overlay": measured and simulated
/// torque, speed and following error side by side ({"time": ..., "motor.<id>.<quantity>_measured": ..., ...}).
/// `map_file` maps a vendor export, as for `fit`.
#[pyfunction]
#[pyo3(signature = (config, *, trace_file, map_file=None))]
fn replay(py: Python<'_>, config: &PyConfig, trace_file: PathBuf, map_file: Option<PathBuf>) -> PyResult<Py<PyDict>> {
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let (ids, linear, measured, simulated) = py
        .detach(|| -> Result<_, String> {
            let tr = texts(entry);
            let machine = (entry.build)(&cfg).map_err(|e| tr.tr_arg(e.key(), e.detail()).to_string())?;
            let measured = load_trace(&tr, &trace_file, map_file.as_deref(), machine.motors())?.trace;
            let simulated = sim_components::trace::replay(entry, &cfg, &measured)
                .map_err(|e| tr.tr_arg(e.key, &e.detail).to_string())?;
            let ids: Vec<&'static str> = machine.motors().iter().map(|m| m.id).collect();
            let linear: Vec<_> = (0..ids.len()).map(|k| machine.motor_linear(k)).collect();
            Ok((ids, linear, measured, simulated))
        })
        .map_err(PyValueError::new_err)?;
    let found = sim_components::trace::differences(&measured, &simulated);
    let out = PyDict::new(py);
    out.set_item("motor", ids.clone())?;
    for l in [false, true].into_iter().filter(|l| linear.contains(l)) {
        for (k, name) in sim_components::trace::residual_names(l).into_iter().enumerate() {
            out.set_item(
                name,
                column(py, found.iter().zip(&linear).map(|(d, &own)| if own == l { d[k] } else { f64::NAN })),
            )?;
        }
    }
    let overlay = PyDict::new(py);
    overlay.set_item("time", PyArray1::from_vec(py, measured.time.clone()))?;
    for ((id, m), s) in ids.iter().zip(&measured.motors).zip(&simulated.motors) {
        let (m_error, s_error) = (m.following_error(), s.following_error());
        for (name, a, b) in
            [("torque", &m.torque, &s.torque), ("speed", &m.speed, &s.speed), ("following_error", &m_error, &s_error)]
        {
            overlay.set_item(format!("motor.{id}.{name}_measured"), PyArray1::from_vec(py, a.clone()))?;
            overlay.set_item(format!("motor.{id}.{name}_simulated"), PyArray1::from_vec(py, b.clone()))?;
        }
    }
    out.set_item("overlay", overlay)?;
    Ok(out.unbind())
}

/// What a recording says about uncertain values, as probabilities, as `sim-cli posterior` gives it
/// (`sim_components::posterior`). `parameters`: per path its low and high value, every value between them equally likely
/// before the recording. `walkers` x `steps` replays. The result has "rows" (columns "parameter", "config", "low_5",
/// "median", "high_95", "learned"), "draws" (per parameter the kept combinations' values), "effective" (independent draws
/// they are worth), "accepted", and with `predict` > 0 "results": the cycle's results over that many of them (columns
/// "result", "low_5", "median", "high_95", "holds", the share that holds a verdict's limit, NaN for a figure).
#[pyfunction]
#[pyo3(signature = (config, *, trace_file, parameters, map_file=None, walkers=None, steps=200, seed=1, predict=0))]
fn posterior(
    py: Python<'_>,
    config: &PyConfig,
    trace_file: PathBuf,
    parameters: std::collections::BTreeMap<String, (f64, f64)>,
    map_file: Option<PathBuf>,
    walkers: Option<usize>,
    steps: usize,
    seed: u64,
    predict: usize,
) -> PyResult<Py<PyDict>> {
    use sim_components::posterior::{Settings, study};
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let parameters: Vec<_> = parameters.into_iter().map(|(path, (low, high))| (path, low, high)).collect();
    let settings = Settings { walkers: walkers.unwrap_or((4 * parameters.len()).max(16)), steps, seed };
    let (found, results) = py
        .detach(|| -> Result<_, String> {
            let tr = texts(entry);
            let wrong = |e: ConfigError| tr.tr_arg(e.key(), e.detail()).to_string();
            let machine = (entry.build)(&cfg).map_err(wrong)?;
            let trace = load_trace(&tr, &trace_file, map_file.as_deref(), machine.motors())?.trace;
            let found = study(entry, &cfg, &trace, &parameters, settings)
                .map_err(|e| tr.tr_arg(e.key, &e.detail).to_string())?;
            let results = if predict > 0 { found.predict(entry, &cfg, predict).map_err(wrong)? } else { Vec::new() };
            Ok((found, results))
        })
        .map_err(PyValueError::new_err)?;
    let (out, rows, draws) = (PyDict::new(py), PyDict::new(py), PyDict::new(py));
    rows.set_item("parameter", found.rows.iter().map(|r| r.parameter.as_str()).collect::<Vec<_>>())?;
    rows.set_item("config", column(py, found.rows.iter().map(|r| r.config)))?;
    rows.set_item("low_5", column(py, found.rows.iter().map(|r| r.low)))?;
    rows.set_item("median", column(py, found.rows.iter().map(|r| r.median)))?;
    rows.set_item("high_95", column(py, found.rows.iter().map(|r| r.high)))?;
    rows.set_item("learned", column(py, found.rows.iter().map(|r| r.learned)))?;
    let kept: Vec<Vec<f64>> = found.draws().collect();
    for (j, r) in found.rows.iter().enumerate() {
        draws.set_item(&r.parameter, column(py, kept.iter().map(|d| d[j])))?;
    }
    out.set_item("rows", rows)?;
    out.set_item("draws", draws)?;
    out.set_item("effective", found.effective)?;
    out.set_item("accepted", found.accepted)?;
    if predict > 0 {
        let table = PyDict::new(py);
        table.set_item("result", results.iter().map(|p| p.result.as_str()).collect::<Vec<_>>())?;
        table.set_item("low_5", column(py, results.iter().map(|p| p.low)))?;
        table.set_item("median", column(py, results.iter().map(|p| p.median)))?;
        table.set_item("high_95", column(py, results.iter().map(|p| p.high)))?;
        table.set_item("holds", column(py, results.iter().map(|p| p.holds.unwrap_or(f64::NAN))))?;
        out.set_item("results", table)?;
    }
    Ok(out.unbind())
}

/// The cycle run with `effects.<effect>` on and with it off, as `sim-cli compare` runs it: "time" and per signal
/// "<id>.on" and "<id>.off", once per millisecond of the measured pass (every signal, or those `signals` names), and
/// "differences": columns "signal", "unit", "peak_difference", "rms_difference" of on less off.
#[pyfunction]
#[pyo3(signature = (config, *, effect, signals=None))]
fn compare(py: Python<'_>, config: &PyConfig, effect: &str, signals: Option<Vec<String>>) -> PyResult<Py<PyDict>> {
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let found = py
        .detach(|| sim_components::analysis::compare_effect(entry, &cfg, effect))
        .map_err(|e| config_error(entry, e))?;
    // Every signal but the time, which is the first column anyway.
    let chosen: Vec<usize> = match signals {
        None => (1..found.signals.len()).collect(),
        Some(ids) => ids
            .iter()
            .map(|id| found.signals.iter().position(|s| &s.id == id).ok_or_else(|| PyKeyError::new_err(id.clone())))
            .collect::<PyResult<_>>()?,
    };
    let out = PyDict::new(py);
    let matches: Vec<_> = found.matches().collect();
    out.set_item("matched_samples", matches.len())?;
    out.set_item("on_samples", found.on.len())?;
    out.set_item("off_samples", found.off.len())?;
    out.set_item("time", column(py, matches.iter().map(|at| found.on[at.row][0])))?;
    for &i in &chosen {
        out.set_item(format!("{}.on", found.signals[i].id), column(py, matches.iter().map(|at| found.on[at.row][i])))?;
        out.set_item(
            format!("{}.off", found.signals[i].id),
            column(py, matches.iter().map(|at| at.value(|j| found.off[j][i]))),
        )?;
    }
    let differences = PyDict::new(py);
    let apart: Vec<(f64, f64)> = chosen.iter().map(|&i| found.difference(i)).collect();
    differences.set_item("signal", chosen.iter().map(|&i| found.signals[i].id.clone()).collect::<Vec<_>>())?;
    differences.set_item("unit", chosen.iter().map(|&i| found.signals[i].unit.clone()).collect::<Vec<_>>())?;
    differences.set_item("peak_difference", column(py, apart.iter().map(|d| d.0)))?;
    differences.set_item("rms_difference", column(py, apart.iter().map(|d| d.1)))?;
    out.set_item("differences", differences)?;
    Ok(out.unbind())
}

/// The sizing report a customer signs, written to `path` as `sim-cli report` writes it: PDF for a path ending in .pdf,
/// HTML otherwise, in `lang`; `bands=True` adds the error bands, `numerics=True` the numerical error of every
/// figure and check. True where no check failed (with `bands`, in its worst case either; with `numerics`, by more than its
/// numerical error): a check the config asks for that was not judged makes no failure, so True does not say every check
/// passed. The report lists those not judged; `not_judged` gives them.
#[pyfunction]
#[pyo3(signature = (config, path, *, bands=false, lang="en", numerics=false))]
fn report(py: Python<'_>, config: &PyConfig, path: PathBuf, bands: bool, lang: &str, numerics: bool) -> PyResult<bool> {
    if !LANGUAGES.contains(&lang) {
        return Err(PyValueError::new_err(format!("unknown language: {lang}")));
    }
    let (entry, config) = (config.entry, config.clone());
    let lang = lang.to_string();
    py.detach(|| -> Result<bool, String> {
        let tr = translations(&lang, entry);
        let source = config.source.clone().unwrap_or_else(|| tr.tr("report-default-config").to_string());
        let report = sim_components::report::make(
            entry,
            &config.text,
            &source,
            &config.base,
            &config.cfg,
            [bands, numerics],
            &tr,
        )
        .map_err(|e| tr.tr_arg(e.key(), e.detail()).to_string())?;
        let pdf = path.extension().is_some_and(|e| e.eq_ignore_ascii_case("pdf"));
        let bytes = if pdf { report.pdf() } else { report.html(&lang).into_bytes() };
        std::fs::write(&path, bytes).map_err(|e| format!("{}: {e}", path.display()))?;
        Ok(report.passed)
    })
    .map_err(PyValueError::new_err)
}

/// What keeps the dataset folder `path` from being published (datasets/README.md), as `sim-cli check-dataset` lists it:
/// one text per problem, none for a folder that is ready.
#[pyfunction]
fn check_dataset(py: Python<'_>, path: PathBuf) -> Vec<String> {
    py.detach(|| sim_components::dataset::check(&path))
}

/// The machine with its config as an FMI 2.0 (`fmi=2`) or 3.0 (`fmi=3`) Co-Simulation FMU written to `path`, as
/// `sim-cli fmu` writes it, with the descriptions in `lang`. `binaries` are the sim-fmi libraries it carries (a .dll,
/// .so or .dylib each, one per platform), which Python has none of beside it: build them with
/// `cargo build -p sim-fmi --release`.
#[pyfunction]
#[pyo3(signature = (config, path, *, binaries, fmi=2, lang="en", author="", model_version="", licence=""))]
#[allow(clippy::too_many_arguments)] // Python names them.
fn fmu(
    config: &PyConfig,
    path: PathBuf,
    binaries: Vec<PathBuf>,
    fmi: u8,
    lang: &str,
    author: &str,
    model_version: &str,
    licence: &str,
) -> PyResult<()> {
    let by = sim_fmi::Signature { author: author.into(), version: model_version.into(), licence: licence.into() };
    let (model, binaries) = fmu_parts(config, &binaries, fmi, lang)?;
    let bytes = model.signed(&by).archive(binaries).map_err(|e| packed(config, e))?;
    std::fs::write(&path, bytes).map_err(|e| PyValueError::new_err(format!("{}: {e}", path.display())))
}

fn packed(config: &PyConfig, (key, detail): (&'static str, String)) -> PyErr {
    PyValueError::new_err(sim_fmi::texts("en", config.entry).tr_arg(key, &detail))
}

/// The FMU of `fmu` before it is packed, and its binaries read.
type FmuParts = (sim_fmi::Model, Vec<(String, Vec<u8>)>);

fn fmu_parts(config: &PyConfig, binaries: &[PathBuf], fmi: u8, lang: &str) -> PyResult<FmuParts> {
    if fmi != 2 && fmi != 3 {
        return Err(PyValueError::new_err(format!("fmi {fmi}: 2 or 3")));
    }
    if !LANGUAGES.contains(&lang) {
        return Err(PyValueError::new_err(format!("unknown language: {lang}")));
    }
    if binaries.is_empty() {
        return Err(PyValueError::new_err("give the sim-fmi binaries the FMU carries"));
    }
    let entry = config.entry;
    let text = config.cfg.to_text().map_err(|e| config_error(entry, e))?;
    let model = sim_fmi::Model::for_export(entry, &text, lang, fmi).map_err(|e| config_error(entry, e))?;
    let read = |binary: &PathBuf| {
        let name = binary.file_name().and_then(|n| n.to_str()).unwrap_or("").to_string();
        let bytes =
            sim_core::files::read(binary).map_err(|e| PyValueError::new_err(format!("{}: {e}", binary.display())));
        Ok::<_, PyErr>((name, bytes?))
    };
    Ok((model, binaries.iter().map(read).collect::<PyResult<_>>()?))
}

/// The machine as an Asset Administration Shell (.aasx) with its FMU, as `sim-cli aas`; `shell` the text of the shell file.
#[pyfunction]
#[pyo3(signature = (config, shell, path, *, binaries, fmi=2, lang="en"))]
fn aas(config: &PyConfig, shell: &str, path: PathBuf, binaries: Vec<PathBuf>, fmi: u8, lang: &str) -> PyResult<()> {
    let shell = sim_components::shell::Shell::parse(shell).map_err(PyValueError::new_err)?;
    let (model, binaries) = fmu_parts(config, &binaries, fmi, lang)?;
    let model = model.signed(&sim_fmi::shell::signature(&shell));
    let bytes = sim_fmi::shell::package(&shell, &model, binaries, (&config.base, &config.cfg, &config.text))
        .map_err(|e| packed(config, e))?;
    std::fs::write(&path, bytes).map_err(|e| PyValueError::new_err(format!("{}: {e}", path.display())))
}

/// The columns of `Sim.fault_report` for `sim`.
fn report_columns<'py>(py: Python<'py>, entry: &MachineEntry, sim: &Sim) -> PyResult<Bound<'py, PyDict>> {
    let lines = sim.fault_report();
    let tr = texts(entry);
    let motors: Vec<&'static str> = sim.machine.motors().iter().map(|m| m.id).collect();
    let out = PyDict::new(py);
    out.set_item("part", lines.iter().map(|l| l.part.clone()).collect::<Vec<_>>())?;
    out.set_item("kind", lines.iter().map(|l| l.kind.clone()).collect::<Vec<_>>())?;
    out.set_item("severity", lines.iter().map(|l| l.severity).collect::<Vec<_>>())?;
    out.set_item("start_s", lines.iter().map(|l| l.start_s).collect::<Vec<_>>())?;
    out.set_item("begun", lines.iter().map(|l| l.begun).collect::<Vec<_>>())?;
    let detected = |l: &sim_components::inject::FaultLine| {
        l.detected.as_ref().map(|(t, s)| (tr.tr(t.monitor.key()), motors[t.drive], *s))
    };
    out.set_item("detected_by", lines.iter().map(|l| detected(l).map(|d| d.0)).collect::<Vec<_>>())?;
    out.set_item("detected_motor", lines.iter().map(|l| detected(l).map(|d| d.1)).collect::<Vec<_>>())?;
    out.set_item("detected_after_s", lines.iter().map(|l| detected(l).map(|d| d.2)).collect::<Vec<_>>())?;
    Ok(out)
}

/// Simulates `time` seconds as `run` does (the cycle, a move, a path or a trajectory) and returns what the injected faults did, as
/// the columns of `Sim.fault_report`: part, kind, severity, start_s, begun, detected_by, detected_motor, detected_after_s. Switch
/// on `effects.drive_monitoring` for the drives to trip.
#[pyfunction]
#[pyo3(signature = (config, *, cycle=false, move_to=None, path=None, path_file=None, trajectory=None, time_optimal=false, time=2.0))]
fn fault_run<'py>(
    py: Python<'py>,
    config: &PyConfig,
    cycle: bool,
    move_to: Option<Vec<f64>>,
    path: Option<String>,
    path_file: Option<String>,
    trajectory: Option<String>,
    time_optimal: bool,
    time: f64,
) -> PyResult<Bound<'py, PyDict>> {
    if !(time.is_finite() && time >= 0.0) {
        return Err(PyValueError::new_err("time must be finite and not negative"));
    }
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let sim = py
        .detach(|| -> Result<Sim, String> {
            let tr = texts(entry);
            let mut sim = Sim::new(entry, &cfg).map_err(|e| tr.tr_arg(e.key(), e.detail()))?;
            if let Some(command) = motion(
                entry,
                &sim,
                &cfg,
                cycle,
                move_to,
                path.as_deref(),
                path_file.as_deref(),
                trajectory.as_deref(),
                time_optimal,
            )? {
                sim.command(command).map_err(|e| tr.tr(e.key).to_string())?;
            }
            // The cap is on the steps of this machine's base step, as `run` and `Sim.step` have it.
            let steps = (time / sim.dt).round();
            if steps > MAX_RUN_STEPS {
                return Err(format!("time = {time} s: at most {MAX_RUN_STEPS:.0e} base steps of {} s", sim.dt));
            }
            for _ in 0..steps as u64 {
                sim.step();
                sim.check().map_err(|e| tr.tr_arg(e.key(), e.detail()))?;
            }
            Ok(sim)
        })
        .map_err(PyValueError::new_err)?;
    report_columns(py, entry, &sim)
}

/// Every part and kind of fault the machine takes (`sim-cli faults`), as columns: "part", "kind", "ok" (the config takes it) and
/// "reason" (why not, in words: the effect to switch on, the config values it lacks, or that the failure is not modelled; "" where
/// it is taken). Inject one with `config["fault"] = [{"part": ..., "kind": ..., "severity": 1.0, "start_s": 0.5}]`.
#[pyfunction]
fn faults<'py>(py: Python<'py>, config: &PyConfig) -> PyResult<Bound<'py, PyDict>> {
    let entry = config.entry;
    let rows = sim_components::inject::fault_table(entry, &config.cfg).map_err(|e| config_error(entry, e))?;
    let tr = texts(entry);
    let out = PyDict::new(py);
    out.set_item("part", rows.iter().map(|r| r.part.clone()).collect::<Vec<_>>())?;
    out.set_item("kind", rows.iter().map(|r| r.kind.clone()).collect::<Vec<_>>())?;
    out.set_item("ok", rows.iter().map(|r| r.refused.is_none()).collect::<Vec<_>>())?;
    let reason =
        |r: &sim_components::inject::FaultRow| r.refused.as_ref().map_or(String::new(), |(key, d)| tr.tr_arg(key, d));
    out.set_item("reason", rows.iter().map(reason).collect::<Vec<_>>())?;
    Ok(out)
}

/// Writes labelled recordings of faults into the new or empty folder `folder`, as `sim-cli faults --dataset`: `draws` machines within
/// the config's `[bounds]` run their cycle healthy and with each fault of `config["fault"]` (without one, every fault the config
/// takes) at each share of `severities`; with `onset` the fault begins somewhere within the recording. `time` s each (None: two passes
/// of the cycle), sampled every `sample_s`. Returns "runs", "refused", "unseen" and "left_out", counts; docs/python.md has the files.
#[pyfunction]
#[pyo3(signature = (config, folder, *, draws=10, seed=1, severities=vec![1.0], onset=false, time=None, sample_s=1e-3))]
#[allow(clippy::too_many_arguments)] // the options of the command
fn fault_dataset<'py>(
    py: Python<'py>,
    config: &PyConfig,
    folder: std::path::PathBuf,
    draws: usize,
    seed: u64,
    severities: Vec<f64>,
    onset: bool,
    time: Option<f64>,
    sample_s: f64,
) -> PyResult<Bound<'py, PyDict>> {
    use sim_components::fault_data::{How, Plan};
    use sim_components::provenance::{Provenance, table};
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let refused = |e| config_error(entry, e);
    let resolved = sim_components::catalog::resolve(entry, &cfg).map_err(refused)?;
    let made = table(Some(&Provenance::of(entry, &config.text, &config.base, &resolved).map_err(refused)?), &[]);
    let how = How { draws, seed, sample_s, time_s: time, severities, onset };
    let (done, left_out) = py
        .detach(|| {
            let plan = Plan::new(entry, &cfg, how)?;
            Ok((plan.write(&folder, made, |_| ())?, plan.left_out.len()))
        })
        .map_err(refused)?;
    let out = PyDict::new(py);
    out.set_item("runs", done.runs)?;
    out.set_item("refused", done.refused)?;
    out.set_item("unseen", done.unseen)?;
    out.set_item("left_out", left_out)?;
    Ok(out)
}

/// A simulation stepped from Python, for a controller of the user's own: each `step` runs one controller cycle
/// (`profile.setpoint_interval_s`, or `time` seconds) with the given torques, speeds or position setpoints held over it
/// (`sim_components::DriveMode`), and returns every signal at its end. What it ran is recorded as `analyze` measures a
/// cycle, so `analyze()` and `verdicts()` judge it as they judge the built-in controller's run.
/// shortcut: a step holds the GIL (a cycle is short); release it if long steps from several threads are wanted.
#[pyclass(name = "Sim", module = "kinematics_sim", unsendable)]
struct PySim {
    entry: &'static MachineEntry,
    cfg: sim_core::Config,
    sim: Sim,
    tally: sim_components::analysis::Tally,
    cycle: f64,
    ids: Vec<String>,
    sample: Vec<f64>,
    max_points: usize,
}

impl PySim {
    fn signal_dict<'py>(&mut self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        self.sim.sample(&mut self.sample);
        let out = PyDict::new(py);
        for (id, value) in self.ids.iter().zip(&self.sample) {
            out.set_item(id, *value)?;
        }
        Ok(out)
    }

    fn refused(&self, key: &str) -> PyErr {
        PyValueError::new_err(texts(self.entry).tr(key).to_string())
    }

    /// One finite value per motor; `what` names them in the message.
    fn per_motor(&self, values: &[f64], what: &str) -> PyResult<()> {
        let motors = self.sim.machine.motors().len();
        if values.len() != motors || values.iter().any(|v| !v.is_finite()) {
            return Err(PyValueError::new_err(format!("{what}: {motors} finite values, one per motor")));
        }
        Ok(())
    }

    fn load(&self) -> CycleLoad {
        self.tally.clone().finish(&self.sim, self.sim.time())
    }
}

#[pymethods]
impl PySim {
    /// The machine of `config` at rest at its start pose, drives enabled, every motor in position mode. The operating
    /// points `analyze(points=True)` gives (and the path-error rows) are kept to at most `max_points` per motor,
    /// thinned evenly over the run (at least 2), so a run of any length needs bounded memory; every verdict and column
    /// is counted from every sample all the same.
    #[new]
    #[pyo3(signature = (config, *, max_points=100_000))]
    fn new(config: &PyConfig, max_points: usize) -> PyResult<Self> {
        let (entry, cfg) = (config.entry, config.cfg.clone());
        let sim = Sim::new(entry, &cfg).map_err(|e| config_error(entry, e))?;
        let cycle = cfg.positive("profile.setpoint_interval_s").map_err(|e| config_error(entry, e))?;
        let mut tally = sim_components::analysis::Tally::new(&sim, false);
        tally.limit_plots(max_points, &cfg);
        let ids = sim.signal_infos().into_iter().map(|s| s.id).collect();
        Ok(Self { entry, cfg, sim, tally, cycle, ids, sample: Vec::new(), max_points })
    }

    /// Runs one controller cycle, or `time` seconds (whole base steps), and returns every signal at its end as
    /// `{signal id: float}`. At most one of: `torque` (N m per motor, N on a linear motor: torque mode), `velocity`
    /// (rad/s per motor, m/s on a linear motor: velocity mode), `setpoint` (per tool axis: position mode,
    /// interpolated over `profile.setpoint_interval_s` as from a PLC). With none, the drives keep their modes and setpoints.
    #[pyo3(signature = (*, torque=None, velocity=None, setpoint=None, time=None))]
    fn step<'py>(
        &mut self,
        py: Python<'py>,
        torque: Option<Vec<f64>>,
        velocity: Option<Vec<f64>>,
        setpoint: Option<Vec<f64>>,
        time: Option<f64>,
    ) -> PyResult<Bound<'py, PyDict>> {
        if [torque.is_some(), velocity.is_some(), setpoint.is_some()].iter().filter(|g| **g).count() > 1 {
            return Err(PyValueError::new_err("give at most one of torque, velocity, setpoint"));
        }
        let time = time.unwrap_or(self.cycle);
        let steps = (time / self.sim.dt).round();
        if !(1.0..=MAX_RUN_STEPS).contains(&steps) {
            return Err(PyValueError::new_err(format!("time = {time} s: 1 to {MAX_RUN_STEPS:.0e} base steps")));
        }
        let motors = self.sim.machine.motors().len();
        let modes: Option<Vec<DriveMode>> = match (&torque, &velocity) {
            (Some(t), _) => {
                self.per_motor(t, "torque")?;
                Some(t.iter().map(|t| DriveMode::Torque(*t)).collect())
            }
            (_, Some(v)) => {
                self.per_motor(v, "velocity")?;
                Some(v.iter().map(|v| DriveMode::Velocity(*v)).collect())
            }
            _ => setpoint.as_ref().map(|_| vec![DriveMode::Position; motors]),
        };
        for (k, mode) in modes.into_iter().flatten().enumerate() {
            if mode != self.sim.control.drives[k].mode() {
                self.sim.set_drive_mode(k, mode).map_err(|e| self.refused(e.key))?;
            }
        }
        if let Some(target) = setpoint
            && target != self.sim.control.external_setpoint()
        {
            self.sim.command(Command::Setpoint(target)).map_err(|e| self.refused(e.key))?;
        }
        for _ in 0..steps as u64 {
            self.sim.step();
            self.sim.check().map_err(|e| PyValueError::new_err(texts(self.entry).tr_arg(e.key(), e.detail())))?;
            self.tally.step(&self.sim);
        }
        self.signal_dict(py)
    }

    /// Stops the machine in stop category 0, 1 or 2 (`sim_components::StopCategory`): 0 takes the torque off at
    /// once, 1 brakes every drive on its quick-stop ramp and then takes it off, 2 brakes the plan and holds with the
    /// torque on. The stop runs in the `step`s that follow; `enable` switches the drives on again.
    fn stop(&mut self, category: u8) -> PyResult<()> {
        let category = sim_components::StopCategory::from_number(category)
            .ok_or_else(|| PyValueError::new_err(format!("category {category}: 0, 1 or 2")))?;
        self.sim.command(Command::Halt(category)).map_err(|e| self.refused(e.key))
    }

    /// Switches the drives on again after a stop, holding where the motors stand.
    fn enable(&mut self) -> PyResult<()> {
        self.sim.command(Command::Enable).map_err(|e| self.refused(e.key))
    }

    /// Every signal now, as `{signal id: float}`.
    fn signals<'py>(&mut self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        self.signal_dict(py)
    }

    /// What the drives read now, as `{signal id: float}` with the ids of `signals`: per motor "angle_setpoint", "angle" (the
    /// encoder's, with its noise, counts and faults), "speed_command", "speed" (from the encoder, filtered), "torque_command",
    /// "current" (the current sensors'), "voltage" and "dc_link_voltage". A real controller has these and not `signals`.
    fn readings<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        use sim_components::fault_data::{READINGS, readings};
        let mut values = Vec::new();
        readings(&self.sim, &mut values);
        let out = PyDict::new(py);
        for (motor, row) in self.sim.machine.motors().iter().zip(values.chunks(READINGS.len())) {
            for (name, value) in READINGS.iter().zip(row) {
                out.set_item(format!("motor.{}.{name}", motor.id), *value)?;
            }
        }
        Ok(out)
    }

    /// The tool axes as columns: "id", "unit", "min", "max".
    #[getter]
    fn axes<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let (axes, out) = (self.sim.machine.axes(), PyDict::new(py));
        out.set_item("id", axes.iter().map(|a| a.id).collect::<Vec<_>>())?;
        out.set_item("unit", axes.iter().map(|a| a.unit).collect::<Vec<_>>())?;
        out.set_item("min", axes.iter().map(|a| a.min).collect::<Vec<_>>())?;
        out.set_item("max", axes.iter().map(|a| a.max).collect::<Vec<_>>())?;
        Ok(out)
    }

    /// The motors as columns: "id", "torque" (the most the motor gives with its drive, N m, or N on a linear motor) and "speed" (the
    /// fastest it may turn, rad/s, or m/s).
    #[getter]
    fn motors<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let (motors, out) = (self.sim.machine.motors(), PyDict::new(py));
        let of = |k: usize| self.sim.control.drive_params_of(k);
        let torque = |k| of(k).torque_of(of(k).max_current.min(of(k).drive_max_current));
        out.set_item("id", motors.iter().map(|m| m.id).collect::<Vec<_>>())?;
        out.set_item("torque", (0..motors.len()).map(torque).collect::<Vec<f64>>())?;
        let speed = |k| of(k).max_speed.min(of(k).no_load_speed);
        out.set_item("speed", (0..motors.len()).map(speed).collect::<Vec<f64>>())?;
        Ok(out)
    }

    /// Whether the drives are on: not after a `stop`, nor once a drive has tripped (its DC link's voltage too high, or its
    /// monitoring with effects.drive_monitoring). While they are off a `step` with a torque, speed or setpoint raises.
    #[getter]
    fn enabled(&self) -> bool {
        self.sim.control.enabled()
    }

    /// Injects a fault into the running simulation from now on (`part` and `kind` as `faults` lists them, `severity` 0 to 1). A fault
    /// the machine cannot take is refused with `ValueError`, naming what is missing, and nothing changes. `reset` keeps it.
    #[pyo3(signature = (part, kind, severity=1.0))]
    fn inject_fault(&mut self, part: &str, kind: &str, severity: f64) -> PyResult<()> {
        if part.contains(':') || kind.contains(':') {
            return Err(PyValueError::new_err("part and kind may not contain ':'"));
        }
        self.sim
            .inject(self.entry, &mut self.cfg, &format!("{part}:{kind}:{severity:?}"))
            .map_err(|e| config_error(self.entry, e))
    }

    /// What the injected faults did so far, as columns: "part", "kind", "severity" (now), "start_s", "begun", and where the drives'
    /// monitoring tripped after the fault began "detected_by" (the monitor, else None), "detected_motor", "detected_after_s".
    fn fault_report<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        report_columns(py, self.entry, &self.sim)
    }

    /// The simulated time, s.
    #[getter]
    fn time(&self) -> f64 {
        self.sim.time()
    }

    /// The base step, s.
    #[getter]
    fn dt(&self) -> f64 {
        self.sim.dt
    }

    /// The controller cycle a `step` runs by default, s (`profile.setpoint_interval_s`).
    #[getter]
    fn cycle(&self) -> f64 {
        self.cycle
    }

    /// Each motor's mode: "position", "velocity" or "torque".
    #[getter]
    fn modes(&self) -> Vec<&'static str> {
        let name = |d: &sim_components::drive::Drive| match d.mode() {
            DriveMode::Position => "position",
            DriveMode::Velocity(_) => "velocity",
            DriveMode::Torque(_) => "torque",
        };
        self.sim.control.drives.iter().map(name).collect()
    }

    /// Back to the start: at rest at the start pose, position mode, time 0, the recording empty.
    fn reset(&mut self) -> PyResult<()> {
        self.sim = Sim::new(self.entry, &self.cfg).map_err(|e| config_error(self.entry, e))?;
        self.tally = sim_components::analysis::Tally::new(&self.sim, false);
        self.tally.limit_plots(self.max_points, &self.cfg);
        Ok(())
    }

    /// The load per motor over the run since the start or the last `reset`, in the columns of `analyze`
    /// ("cycle_s" is the time run).
    #[pyo3(signature = (*, points=false))]
    fn analyze<'py>(&self, py: Python<'py>, points: bool) -> PyResult<Bound<'py, PyDict>> {
        load_columns(py, motor_kinds(&self.sim), &self.load(), points)
    }

    /// The verdicts on the run since the start or the last `reset`, in the columns of `verdicts`: "check", "motor",
    /// "value", "limit", "ok".
    fn verdicts<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let found =
            sim_components::analysis::verdicts(&self.cfg, &self.load()).map_err(|e| config_error(self.entry, e))?;
        let motors: Vec<&'static str> = self.sim.machine.motors().iter().map(|m| m.id).collect();
        let out = PyDict::new(py);
        out.set_item("check", found.iter().map(|v| v.check).collect::<Vec<_>>())?;
        out.set_item("motor", found.iter().map(|v| v.motor.map(|k| motors[k])).collect::<Vec<_>>())?;
        out.set_item("value", PyArray1::from_vec(py, found.iter().map(|v| v.value).collect()))?;
        out.set_item("limit", PyArray1::from_vec(py, found.iter().map(|v| v.limit).collect()))?;
        out.set_item("ok", PyArray1::from_vec(py, found.iter().map(|v| v.ok).collect()))?;
        Ok(out)
    }
}

pyo3::create_exception!(
    kinematics_sim,
    Cancelled,
    pyo3::exceptions::PyException,
    "A `Job` was cancelled (`Job.cancel()`) while its callable ran."
);

/// A long analysis to watch and to stop from another thread: `run(callable)` calls `callable` on this thread, and every
/// analysis it calls is counted in `done` / `total` and ends soon after `cancel()` with `Cancelled`. The analyses
/// release the GIL but run their batches on worker threads that belong to the job; none hands its work to a thread
/// the job does not follow.
#[pyclass(name = "Job", module = "kinematics_sim")]
struct PyJob {
    progress: std::sync::Arc<sim_components::analysis::Progress>,
}

#[pymethods]
impl PyJob {
    #[new]
    fn new() -> Self {
        PyJob { progress: Default::default() }
    }

    /// Stops the job: no further run starts, and `run` raises `Cancelled` once the runs under way have ended. From
    /// any thread; cancelling a job that has ended or never ran does nothing until it is run (then it stops at once).
    fn cancel(&self) {
        self.progress.cancel.store(true, std::sync::atomic::Ordering::Relaxed);
    }

    /// Runs finished so far.
    #[getter]
    fn done(&self) -> usize {
        self.progress.done.load(std::sync::atomic::Ordering::Relaxed)
    }

    /// Runs planned so far; later batches (refinement rounds, the next call of the callable) add to it.
    #[getter]
    fn total(&self) -> usize {
        self.progress.total.load(std::sync::atomic::Ordering::Relaxed)
    }

    #[getter]
    fn cancelled(&self) -> bool {
        self.progress.cancel.load(std::sync::atomic::Ordering::Relaxed)
    }

    /// The result of `callable()`, which belongs to this job while it runs; `Cancelled` where the job was cancelled.
    fn run(&self, py: Python<'_>, callable: &Bound<'_, PyAny>) -> PyResult<Py<PyAny>> {
        // PyO3 turns an unwind that reaches a `#[pyfunction]` into a `PanicException` and drops its payload, so the
        // `Cancelled` unwind of the core arrives here as one: with the cancel flag set, that is what it is. (A real
        // panic at the same moment is reported as cancelled, too: the job was being stopped anyway.) Called through the
        // C API: PyO3's own fetch of a `PanicException` prints it with a traceback and resumes the unwind, which for
        // a cancel is noise; here it is cleared unprinted. Any other error is fetched as PyO3 does.
        let call = || {
            // SAFETY: the GIL is held (`py`) and `callable` is a live object; a non-null result is a new reference.
            let result = unsafe { pyo3::ffi::PyObject_CallNoArgs(callable.as_ptr()) };
            if !result.is_null() {
                return Ok(unsafe { Bound::from_owned_ptr(py, result) });
            }
            let panic = py.get_type::<pyo3::panic::PanicException>();
            // SAFETY: as above; an exception is set, as the call returned null.
            if self.cancelled() && unsafe { pyo3::ffi::PyErr_ExceptionMatches(panic.as_ptr()) } != 0 {
                unsafe { pyo3::ffi::PyErr_Clear() };
                return Err(Cancelled::new_err("cancelled"));
            }
            Err(PyErr::fetch(py))
        };
        match sim_components::analysis::with_progress(&self.progress, call) {
            Err(sim_components::analysis::Cancelled) => Err(Cancelled::new_err("cancelled")),
            Ok(Err(e)) if self.cancelled() && e.is_instance_of::<pyo3::panic::PanicException>(py) => {
                Err(Cancelled::new_err("cancelled"))
            }
            Ok(result) => result.map(Bound::unbind),
        }
    }
}

/// The program itself: `version`, `commit` ("" for a build without git), `modified` (the source was changed since that
/// commit) and `catalogue_sha256`.
#[pyfunction]
fn build(py: Python<'_>) -> PyResult<Py<PyAny>> {
    let mut table = sim_components::provenance::table(None, &[]);
    table.remove("date");
    from_toml(py, &toml::Value::Table(table))
}

#[pymodule]
fn kinematics_sim(m: &Bound<'_, PyModule>) -> PyResult<()> {
    sim_components::provenance::built_from(sim_build::COMMIT, sim_build::MODIFIED);
    m.add_function(wrap_pyfunction!(build, m)?)?;
    m.add_class::<PyJob>()?;
    m.add("Cancelled", m.py().get_type::<Cancelled>())?;
    m.add_class::<PyConfig>()?;
    m.add_class::<PySim>()?;
    m.add_function(wrap_pyfunction!(machines, m)?)?;
    m.add_function(wrap_pyfunction!(named_files, m)?)?;
    m.add_function(wrap_pyfunction!(signals, m)?)?;
    m.add_function(wrap_pyfunction!(label, m)?)?;
    m.add_function(wrap_pyfunction!(run, m)?)?;
    m.add_function(wrap_pyfunction!(analyze, m)?)?;
    m.add_function(wrap_pyfunction!(path_notes, m)?)?;
    m.add_function(wrap_pyfunction!(verdicts, m)?)?;
    m.add_function(wrap_pyfunction!(numerics, m)?)?;
    m.add_function(wrap_pyfunction!(not_judged, m)?)?;
    m.add_function(wrap_pyfunction!(left_out, m)?)?;
    m.add_function(wrap_pyfunction!(sizing, m)?)?;
    m.add_function(wrap_pyfunction!(search_parts, m)?)?;
    m.add_function(wrap_pyfunction!(sweep, m)?)?;
    m.add_function(wrap_pyfunction!(optimise, m)?)?;
    m.add_function(wrap_pyfunction!(fit, m)?)?;
    m.add_function(wrap_pyfunction!(identify, m)?)?;
    m.add_function(wrap_pyfunction!(step, m)?)?;
    m.add_function(wrap_pyfunction!(bode, m)?)?;
    m.add_function(wrap_pyfunction!(tuning, m)?)?;
    m.add_function(wrap_pyfunction!(margins, m)?)?;
    m.add_function(wrap_pyfunction!(modes, m)?)?;
    m.add_function(wrap_pyfunction!(sensitivity, m)?)?;
    m.add_function(wrap_pyfunction!(global_sensitivity, m)?)?;
    m.add_function(wrap_pyfunction!(posterior, m)?)?;
    m.add_function(wrap_pyfunction!(replay, m)?)?;
    m.add_function(wrap_pyfunction!(compare, m)?)?;
    m.add_function(wrap_pyfunction!(report, m)?)?;
    m.add_function(wrap_pyfunction!(check_dataset, m)?)?;
    m.add_function(wrap_pyfunction!(fmu, m)?)?;
    m.add_function(wrap_pyfunction!(accuracy, m)?)?;
    m.add_function(wrap_pyfunction!(design::why, m)?)?;
    m.add_function(wrap_pyfunction!(design::explain, m)?)?;
    m.add_function(wrap_pyfunction!(design::best_order, m)?)?;
    m.add_function(wrap_pyfunction!(design::best_place, m)?)?;
    m.add_function(wrap_pyfunction!(design::design, m)?)?;
    m.add_function(wrap_pyfunction!(design::stand, m)?)?;
    m.add_function(wrap_pyfunction!(design::profile_choices, m)?)?;
    m.add_function(wrap_pyfunction!(design::capability, m)?)?;
    m.add_function(wrap_pyfunction!(design::cad, m)?)?;
    m.add_function(wrap_pyfunction!(export::export, m)?)?;
    m.add_function(wrap_pyfunction!(design::linearise, m)?)?;
    m.add_function(wrap_pyfunction!(design::error_budget, m)?)?;
    m.add_function(wrap_pyfunction!(design::learn, m)?)?;
    m.add_function(wrap_pyfunction!(aas, m)?)?;
    m.add_function(wrap_pyfunction!(design::line, m)?)?;
    m.add_function(wrap_pyfunction!(design::cell, m)?)?;
    m.add_function(wrap_pyfunction!(design::urdf_as_machine_file, m)?)?;
    m.add_function(wrap_pyfunction!(design::use_catalog, m)?)?;
    m.add_function(wrap_pyfunction!(design::project_check, m)?)?;
    m.add_function(wrap_pyfunction!(practice::tolerances, m)?)?;
    m.add_function(wrap_pyfunction!(practice::safety, m)?)?;
    m.add_function(wrap_pyfunction!(practice::stopping, m)?)?;
    m.add_function(wrap_pyfunction!(practice::electrics, m)?)?;
    m.add_function(wrap_pyfunction!(practice::supply_networks, m)?)?;
    m.add_function(wrap_pyfunction!(practice::performance_level, m)?)?;
    m.add_function(wrap_pyfunction!(practice::contact_limits, m)?)?;
    m.add_function(wrap_pyfunction!(practice::coupled_margins, m)?)?;
    m.add_function(wrap_pyfunction!(practice::strength, m)?)?;
    m.add_function(wrap_pyfunction!(practice::full_physics, m)?)?;
    m.add_function(wrap_pyfunction!(practice::calibration_poses, m)?)?;
    m.add_function(wrap_pyfunction!(practice::calibrate, m)?)?;
    m.add_function(wrap_pyfunction!(practice::measuring_runs, m)?)?;
    m.add_function(wrap_pyfunction!(practice::measure, m)?)?;
    m.add_function(wrap_pyfunction!(practice::cad_solids, m)?)?;
    m.add_function(wrap_pyfunction!(practice::from_cad, m)?)?;
    m.add_function(wrap_pyfunction!(insight::diagnose, m)?)?;
    m.add_function(wrap_pyfunction!(insight::workspace, m)?)?;
    m.add_function(wrap_pyfunction!(insight::parts, m)?)?;
    m.add_function(wrap_pyfunction!(insight::transmission, m)?)?;
    m.add_function(wrap_pyfunction!(insight::compare_kinematics, m)?)?;
    m.add_function(wrap_pyfunction!(insight::tune, m)?)?;
    m.add_function(wrap_pyfunction!(insight::parameters, m)?)?;
    m.add_function(wrap_pyfunction!(insight::upgrade_text, m)?)?;
    m.add_function(wrap_pyfunction!(faults, m)?)?;
    m.add_function(wrap_pyfunction!(fault_run, m)?)?;
    m.add_function(wrap_pyfunction!(fault_dataset, m)?)?;
    m.add("__version__", env!("CARGO_PKG_VERSION"))?;
    Ok(())
}
