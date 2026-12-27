//! What is needed to build and commission the machine, as `sim-cli` has it: stopping, the safety distance, the stop
//! function's performance level, cables and cabinet, the measuring runs with how exact the model is, the geometry from measured poses, and a machine from a CAD file.

use super::design::{language, made};
use super::{PyConfig, config_error, load_trace};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList};
use sim_components::finding::Findings;
use sim_components::practice::{How, Study};
use sim_components::provenance::Provenance;
use sim_components::report::{Block, Report, study};
use sim_components::step;
use sim_components::trace::Trace;
use sim_components::{
    StopCategory, calibrate as calibration, catalog, full_physics as physics, measure as measuring, mimo,
    practice as commissioning, strength as parts,
};
use sim_core::Config;
use sim_machines::cad_machine::{Plan, joint_of};
use sim_machines::translations;
use std::path::{Path, PathBuf};

fn wrong(e: impl std::fmt::Display) -> PyErr {
    PyValueError::new_err(e.to_string())
}

pub(super) fn resolved(config: &PyConfig) -> PyResult<Config> {
    catalog::resolve(config.entry, &config.cfg).map_err(|e| config_error(config.entry, e))
}

/// A study's `blocks` as a report of their own at `path`, PDF or HTML, with what they were made with; nothing without one.
pub(super) fn save(
    config: &PyConfig,
    title: &str,
    blocks: Vec<Block>,
    passed: bool,
    lang: &str,
    path: Option<&str>,
) -> PyResult<()> {
    let Some(path) = path else { return Ok(()) };
    let refused = |e| config_error(config.entry, e);
    let made = Provenance::of(config.entry, &config.text, &config.base, &resolved(config)?).map_err(refused)?;
    let tr = translations(lang, config.entry);
    let report = Report { passed, ..study(title, tr.tr(config.entry.key), blocks, Some(&made), &tr) };
    sim_core::files::write_atomic(Path::new(path), report.file(path, lang).map_err(refused)?).map_err(wrong)
}

/// The findings as a dict; with `report` also written as PDF or HTML.
fn told(py: Python<'_>, config: &PyConfig, found: &Findings, lang: &str, report: Option<&str>) -> PyResult<Py<PyDict>> {
    let tr = translations(lang, config.entry);
    save(config, found.title, found.blocks(&tr), found.passed(), lang, report)?;
    as_dict(py, found, &tr)
}

pub(super) fn as_dict(py: Python<'_>, found: &Findings, tr: &sim_core::Translations) -> PyResult<Py<PyDict>> {
    let rows = PyList::empty(py);
    for r in &found.rows {
        let row = PyDict::new(py);
        row.set_item("quantity", r.quantity)?;
        row.set_item("of", &r.of)?;
        row.set_item("value", r.value)?;
        row.set_item("standard_error", r.error)?;
        row.set_item("before", r.before)?;
        row.set_item("note", r.note)?;
        row.set_item("unit", r.unit)?;
        row.set_item("limit", r.limit)?;
        row.set_item("ok", r.ok)?;
        row.set_item("low", r.band.map(|b| b[0]))?;
        row.set_item("high", r.band.map(|b| b[1]))?;
        rows.append(row)?;
    }
    let out = PyDict::new(py);
    out.set_item("rows", rows)?;
    out.set_item("passed", found.passed())?;
    out.set_item("notes", found.note_texts(tr))?;
    Ok(out.unbind())
}

/// `told` with the config that has what was found.
fn told_with(
    py: Python<'_>,
    config: &PyConfig,
    found: (&Findings, &Config),
    lang: &str,
    report: Option<&str>,
) -> PyResult<Py<PyDict>> {
    let out = told(py, config, found.0, lang, report)?;
    let cfg = catalog::with_found(config.entry, &config.cfg, found.1).map_err(|e| config_error(config.entry, e))?;
    out.bind(py).set_item("config", Py::new(py, made(config.entry, &cfg)?)?)?;
    Ok(out)
}

/// How far the tool stands off by manufacturing and assembly tolerances, and which matters most.
#[pyfunction]
#[pyo3(signature = (config, *, poses=20, samples=2000, seed=1, report=None, lang="en"))]
pub(super) fn tolerances(
    py: Python<'_>,
    config: &PyConfig,
    poses: usize,
    samples: usize,
    seed: u64,
    report: Option<&str>,
    lang: &str,
) -> PyResult<Py<PyDict>> {
    use sim_components::tolerances::{Settings, study};
    language(lang)?;
    if poses == 0 || samples == 0 {
        return Err(PyValueError::new_err("poses, samples"));
    }
    let (entry, cfg) = (config.entry, resolved(config)?);
    let found =
        py.detach(|| study(entry, &cfg, Settings { poses, samples, seed })).map_err(|e| config_error(entry, e))?;
    told(py, config, &found, lang, report)
}

/// One of `sim_components::practice`'s studies of the machine as it is configured, told.
pub(super) fn studied(
    py: Python<'_>,
    config: &PyConfig,
    what: Study,
    how: How,
    report: Option<&str>,
    lang: &str,
) -> PyResult<Py<PyDict>> {
    language(lang)?;
    let (entry, named) = (config.entry, config.cfg.clone());
    let found =
        py.detach(|| commissioning::study(entry, &named, &named, what, how)).map_err(|e| config_error(entry, e))?;
    told(py, config, &found, lang, report)
}

/// The distance a protective device needs from the machine's own stopping time, stopped at `stops` moments of its cycle;
/// `worst`: the longest stop within the bounds; `bands`: over so many runs the lowest and highest value of each row.
#[pyfunction]
#[pyo3(signature = (config, *, stops=20, worst=true, bands=0, seed=1, report=None, lang="en"))]
pub(super) fn safety(
    py: Python<'_>,
    config: &PyConfig,
    stops: usize,
    worst: bool,
    bands: usize,
    seed: u64,
    report: Option<&str>,
    lang: &str,
) -> PyResult<Py<PyDict>> {
    studied(py, config, Study::Safety, How { stops, worst, samples: bands, seed }, report, lang)
}

/// Time and way of the stops themselves, in `category` (without it `safety.stop_category`).
#[pyfunction]
#[pyo3(signature = (config, *, category=None, stops=20, worst=true, bands=0, seed=1, report=None, lang="en"))]
pub(super) fn stopping(
    py: Python<'_>,
    config: &PyConfig,
    category: Option<u8>,
    stops: usize,
    worst: bool,
    bands: usize,
    seed: u64,
    report: Option<&str>,
    lang: &str,
) -> PyResult<Py<PyDict>> {
    let category = category
        .map(|n| StopCategory::from_number(n).ok_or_else(|| PyValueError::new_err("category must be 0, 1 or 2")))
        .transpose()?;
    studied(py, config, Study::Stop(category), How { stops, worst, samples: bands, seed }, report, lang)
}

/// Motor cables, supply, breaker and the cabinet's warmth over the cycle.
#[pyfunction]
#[pyo3(signature = (config, *, bands=0, seed=1, report=None, lang="en"))]
pub(super) fn electrics(
    py: Python<'_>,
    config: &PyConfig,
    bands: usize,
    seed: u64,
    report: Option<&str>,
    lang: &str,
) -> PyResult<Py<PyDict>> {
    studied(py, config, Study::Electrics, How { samples: bands, seed, ..How::default() }, report, lang)
}

/// The mains and the 24 V network over time: a dip, an outage, short circuits, and whether the brakes open.
#[pyfunction]
#[pyo3(signature = (config, *, bands=0, seed=1, report=None, lang="en"))]
pub(super) fn supply_networks(
    py: Python<'_>,
    config: &PyConfig,
    bands: usize,
    seed: u64,
    report: Option<&str>,
    lang: &str,
) -> PyResult<Py<PyDict>> {
    studied(py, config, Study::Networks, How { samples: bands, seed, ..How::default() }, report, lang)
}

/// The performance level of the stop function: what the risk asks for and what its parts reach.
#[pyfunction]
#[pyo3(signature = (config, *, report=None, lang="en"))]
pub(super) fn performance_level(
    py: Python<'_>,
    config: &PyConfig,
    report: Option<&str>,
    lang: &str,
) -> PyResult<Py<PyDict>> {
    studied(py, config, Study::Performance, How::default(), report, lang)
}

/// How fast the tool may hit a person, by body region, along the cycle.
#[pyfunction]
#[pyo3(signature = (config, *, bands=0, seed=1, report=None, lang="en"))]
pub(super) fn contact_limits(
    py: Python<'_>,
    config: &PyConfig,
    bands: usize,
    seed: u64,
    report: Option<&str>,
    lang: &str,
) -> PyResult<Py<PyDict>> {
    studied(py, config, Study::Contact, How { samples: bands, seed, ..How::default() }, report, lang)
}

/// The stability of all motors' loops together, at each pose of the cycle.
#[pyfunction]
#[pyo3(signature = (config, *, report=None, lang="en"))]
pub(super) fn coupled_margins(
    py: Python<'_>,
    config: &PyConfig,
    report: Option<&str>,
    lang: &str,
) -> PyResult<Py<PyDict>> {
    language(lang)?;
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let found = py.detach(|| mimo::study(entry, &cfg)).map_err(|e| config_error(entry, e))?;
    told(py, config, &found, lang, report)
}

/// Struts, welds, bolts and the stand, judged on the cycle's forces.
#[pyfunction]
#[pyo3(signature = (config, *, report=None, lang="en"))]
pub(super) fn strength(py: Python<'_>, config: &PyConfig, report: Option<&str>, lang: &str) -> PyResult<Py<PyDict>> {
    language(lang)?;
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let found = py.detach(|| parts::study(entry, &cfg)).map_err(|e| config_error(entry, e))?;
    told(py, config, &found, lang, report)
}

/// The cycle with every physical effect on against the config as it is.
#[pyfunction]
#[pyo3(signature = (config, *, report=None, lang="en"))]
pub(super) fn full_physics(
    py: Python<'_>,
    config: &PyConfig,
    report: Option<&str>,
    lang: &str,
) -> PyResult<Py<PyDict>> {
    language(lang)?;
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let made = Provenance::of(entry, &config.text, &config.base, &resolved(config)?);
    let made = made.map_err(|e| config_error(entry, e))?;
    let assumed: Vec<&str> = made.assumed.iter().map(|(key, ..)| key.as_str()).collect();
    let found = py.detach(|| physics::study(entry, &cfg, &assumed)).map_err(|e| config_error(entry, e))?;
    told(py, config, &found, lang, report)
}

/// The table of poses to measure, as CSV text with the measured columns empty.
#[pyfunction]
#[pyo3(signature = (config, *, poses=40))]
pub(super) fn calibration_poses(py: Python<'_>, config: &PyConfig, poses: usize) -> PyResult<String> {
    let (entry, cfg) = (config.entry, resolved(config)?);
    py.detach(|| calibration::plan(entry, &cfg, poses)).map_err(|e| config_error(entry, e))
}

/// The real dimensions and motor zeros from the filled table's text.
#[pyfunction]
#[pyo3(signature = (config, table, *, known_frame=false, report=None, lang="en"))]
pub(super) fn calibrate(
    py: Python<'_>,
    config: &PyConfig,
    table: &str,
    known_frame: bool,
    report: Option<&str>,
    lang: &str,
) -> PyResult<Py<PyDict>> {
    language(lang)?;
    let (entry, cfg) = (config.entry, resolved(config)?);
    let done = py
        .detach(|| calibration::fit(entry, &cfg, &calibration::parse(entry, &cfg, table)?, known_frame))
        .map_err(|e| config_error(entry, e))?;
    told_with(py, config, (&done.findings, &done.config), lang, report)
}

/// Writes the measuring runs and the instructions into `folder`; the files' names.
#[pyfunction]
#[pyo3(signature = (config, folder, *, lang="en"))]
pub(super) fn measuring_runs(config: &PyConfig, folder: PathBuf, lang: &str) -> PyResult<Vec<String>> {
    language(lang)?;
    let (entry, cfg) = (config.entry, resolved(config)?);
    let refused = |e| config_error(entry, e);
    let runs = measuring::plan(entry, &cfg).map_err(refused)?;
    let machine = (entry.build)(&cfg).map_err(refused)?;
    std::fs::create_dir_all(&folder).map_err(wrong)?;
    let mut names = Vec::new();
    for (name, bytes) in measuring::files(machine.as_ref(), &runs, &translations(lang, entry)) {
        sim_core::files::write_atomic(&folder.join(&name), bytes).map_err(wrong)?;
        names.push(name);
    }
    Ok(names)
}

/// Matches masses and friction to the recording `trace_file`, and compares before and after with those of `checks`.
#[pyfunction]
#[pyo3(signature = (config, *, trace_file, checks=Vec::new(), map_file=None, report=None, lang="en"))]
pub(super) fn measure(
    py: Python<'_>,
    config: &PyConfig,
    trace_file: PathBuf,
    checks: Vec<PathBuf>,
    map_file: Option<PathBuf>,
    report: Option<&str>,
    lang: &str,
) -> PyResult<Py<PyDict>> {
    language(lang)?;
    let (entry, cfg) = (config.entry, resolved(config)?);
    let tr = translations(lang, entry);
    let machine = (entry.build)(&cfg).map_err(|e| config_error(entry, e))?;
    let load =
        |file: &Path| load_trace(&tr, file, map_file.as_deref(), machine.motors()).map(|i| i.trace).map_err(wrong);
    let fit = load(&trace_file)?;
    let checks: Vec<(String, Trace)> = checks
        .iter()
        .map(|file| Ok((measuring::name_of(&file.to_string_lossy()), load(file)?)))
        .collect::<PyResult<_>>()?;
    let done = py
        .detach(|| measuring::evaluate(entry, &cfg, &fit, &checks))
        .map_err(|e| PyValueError::new_err(tr.tr_arg(e.key, &e.detail)))?;
    told_with(py, config, (&done.findings, &done.config), lang, report)
}

/// What was left out or taken for granted (a length unit the file does not name) comes as a warning.
fn read_step(py: Python<'_>, path: &Path) -> PyResult<step::Model> {
    let bytes = sim_core::files::read(path).map_err(|e| wrong(format!("{}: {e}", path.display())))?;
    let model = step::read(&bytes, step::TOLERANCE_M)
        .map_err(|e| wrong(format!("{}: {} {}", path.display(), e.key, e.detail)))?;
    let mut tr = sim_core::Translations::default();
    sim_components::I18N.iter().filter(|(l, _)| *l == "en").for_each(|(_, text)| tr.add(text));
    for (key, what) in &model.skipped {
        let said = std::ffi::CString::new(format!("{}: {}: {what}", path.display(), tr.tr(key)))?;
        PyErr::warn(py, &py.get_type::<pyo3::exceptions::PyUserWarning>(), &said, 1)?;
    }
    Ok(model)
}

/// The solids of a STEP file, each with the axes its faces offer for joints.
#[pyfunction]
pub(super) fn cad_solids(py: Python<'_>, path: PathBuf) -> PyResult<Py<PyList>> {
    let model = read_step(py, &path)?;
    let out = PyList::empty(py);
    for solid in &model.solids {
        let row = PyDict::new(py);
        row.set_item("name", &solid.name)?;
        row.set_item("volume_m3", solid.volume)?;
        row.set_item("centre_m", solid.com)?;
        row.set_item("closed", solid.closed)?;
        let faces = PyList::empty(py);
        for (f, joint) in solid.faces.iter().enumerate().filter_map(|(f, face)| Some((f, joint_of(face, "")?))) {
            let face = PyDict::new(py);
            face.set_item("face", f)?;
            face.set_item("moves", if joint.slides { "slides" } else { "turns" })?;
            face.set_item("origin_m", joint.origin)?;
            face.set_item("axis", joint.axis)?;
            faces.append(face)?;
        }
        row.set_item("faces", faces)?;
        out.append(row)?;
    }
    Ok(out.unbind())
}

/// Writes the machine file `machine_file` and its links' meshes beside it, from a STEP file and the text of a plan; the mass
/// of what each joint carries.
#[pyfunction]
pub(super) fn from_cad(py: Python<'_>, path: PathBuf, plan: &str, machine_file: PathBuf) -> PyResult<Vec<f64>> {
    let model = read_step(py, &path)?;
    let refused = |e: sim_core::ConfigError| wrong(format!("{} {}", e.key(), e.detail()));
    let plan = Plan::parse(plan).map_err(refused)?;
    let id = machine_file.file_stem().map_or(String::new(), |s| s.to_string_lossy().into_owned());
    let built = plan.build(&model, &id).map_err(refused)?;
    built.save(&machine_file).map_err(wrong)?;
    Ok(built.chain.bodies.iter().map(|b| b.inertial.mass).collect())
}
