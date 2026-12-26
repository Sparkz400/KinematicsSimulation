//! What the machine is and what shows on it, as `sim-cli` has it: the diagnosis of a fault, the workspace map and the parts
//! list; and what a drive or a gear ratio should be: `transmission`, `compare_kinematics`, `tune` and `parameters`.

use super::design::language;
use super::practice::{resolved, save};
use super::{PyConfig, column, config_error};
use numpy::{PyArray1, PyArrayMethods};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList};
use sim_components::catalog::{Drives, Options, Parts, PriceList, own_prices, parts_list, supplies, vendor_of};
use sim_components::diagnose::{self as diagnosis, Expected, Place};
use sim_components::parameters::{Family, list_resolved};
use sim_components::search::{self, Criterion, SweepRow, Task, parse_ranking};
use sim_components::{report, shapes, tune as tuning};
use sim_core::upgrade::{self, Kind};
use sim_core::{Config, MachineEntry};
use sim_machines::{MACHINES, translations};

/// The most nodes a side of a workspace map: a million nodes, some seconds, and the arrays' memory.
const MOST_NODES: usize = 1001;

/// The signal that shows the config's faults best, and where in it to look, as `sim-cli diagnose`: the cycle is run with
/// the faults and without them. "signals" (columns signal, unit, healthy, faulty, difference, share), "place" (a dict:
/// kind "turning" with motor, order, hz, amplitude_nm, share; "along" with axis, unit, from, to, share; "everywhere", "unclear",
/// "too-small", or "nothing" where no signal differs), "expected" (what the fault's geometry says, dicts alike),
/// "tripped_s", "parted_s" (or None), "compared_s" and "sentences".
#[pyfunction]
#[pyo3(signature = (config, *, report=None, lang="en"))]
pub(super) fn diagnose(py: Python<'_>, config: &PyConfig, report: Option<&str>, lang: &str) -> PyResult<Py<PyDict>> {
    language(lang)?;
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let found = py.detach(|| diagnosis::diagnose(entry, &cfg)).map_err(|e| config_error(entry, e))?;
    let tr = translations(lang, entry);
    save(config, "diagnose-title", found.blocks(&tr), true, lang, report)?;
    let signals = PyDict::new(py);
    signals.set_item("signal", found.findings.iter().map(|f| f.signal.id.clone()).collect::<Vec<_>>())?;
    signals.set_item("unit", found.findings.iter().map(|f| f.signal.unit.clone()).collect::<Vec<_>>())?;
    signals.set_item("healthy", column(py, found.findings.iter().map(|f| f.healthy)))?;
    signals.set_item("faulty", column(py, found.findings.iter().map(|f| f.faulty)))?;
    signals.set_item("difference", column(py, found.findings.iter().map(|f| f.difference)))?;
    signals.set_item("share", column(py, found.findings.iter().map(|f| f.share)))?;
    let turning = |motor: usize, order: f64, hz: f64| -> PyResult<Bound<'_, PyDict>> {
        let out = PyDict::new(py);
        out.set_item("kind", "turning")?;
        out.set_item("motor", found.motors[motor])?;
        out.set_item("order", order)?;
        out.set_item("hz", hz)?;
        Ok(out)
    };
    let along = |axis: usize| -> PyResult<Bound<'_, PyDict>> {
        let out = PyDict::new(py);
        out.set_item("kind", "along")?;
        out.set_item("axis", found.axes[axis])?;
        out.set_item("unit", found.units[axis])?;
        Ok(out)
    };
    let kind = |kind: &str| -> PyResult<Bound<'_, PyDict>> {
        let out = PyDict::new(py);
        out.set_item("kind", kind)?;
        Ok(out)
    };
    let place = match found.place {
        _ if found.findings.is_empty() => kind("nothing")?,
        Place::Turning { motor, order, hz, amplitude, share } => {
            let out = turning(motor, order, hz)?;
            out.set_item("amplitude_nm", amplitude)?;
            out.set_item("share", share)?;
            out
        }
        Place::Along { axis, from, to, share } => {
            let out = along(axis)?;
            out.set_item("from", from)?;
            out.set_item("to", to)?;
            out.set_item("share", share)?;
            out
        }
        Place::Everywhere => kind("everywhere")?,
        Place::Unclear => kind("unclear")?,
        Place::TooSmall => kind("too-small")?,
    };
    let expected = PyList::empty(py);
    for e in &found.expected {
        expected.append(match *e {
            Expected::Turning { motor, order, hz } => turning(motor, order, hz)?,
            // A fault in the motor's winding or its inverter: the order goes by the pole pairs.
            Expected::Winding { motor, order, hz } => {
                let out = turning(motor, order, hz)?;
                out.set_item("kind", "winding")?;
                out
            }
            Expected::Along { axis, at } => {
                let out = along(axis)?;
                out.set_item("at", at)?;
                out
            }
        })?;
    }
    let out = PyDict::new(py);
    out.set_item("signals", signals)?;
    out.set_item("place", place)?;
    out.set_item("expected", expected)?;
    out.set_item("tripped_s", found.tripped_s)?;
    out.set_item("parted_s", found.parted_s)?;
    out.set_item("compared_s", found.compared_s)?;
    out.set_item("sentences", found.lines(&tr))?;
    Ok(out.unbind())
}

/// The workspace map, as `sim-cli workspace` and the app draw it: a slice at `z` of the third axis (the middle of its
/// range without it) with `points` nodes a side. "x" and "y" (the first two axes' places), and as arrays of (points,
/// points), y first: "condition" (inf out of reach), "goes" and "acceleration_m_s2" (the largest the motors' peak torque
/// gives in the worst direction; NaN out of reach); "z", "axes", "units", "rated_condition"; and over the travel range
/// "reached_share", "worst_condition", "above_rated_share", "least_acceleration_m_s2", "most_acceleration_m_s2" (NaN
/// where it goes nowhere).
#[pyfunction]
#[pyo3(signature = (config, *, z=None, points=61, report=None, lang="en"))]
pub(super) fn workspace(
    py: Python<'_>,
    config: &PyConfig,
    z: Option<f64>,
    points: usize,
    report: Option<&str>,
    lang: &str,
) -> PyResult<Py<PyDict>> {
    language(lang)?;
    if !(2..=MOST_NODES).contains(&points) {
        return Err(PyValueError::new_err(format!("points: 2 to {MOST_NODES}")));
    }
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let map = py.detach(|| shapes::workspace(entry, &cfg, z, points)).map_err(|e| config_error(entry, e))?;
    let found = map.findings();
    save(config, found.title, found.blocks(&translations(lang, entry)), true, lang, report)?;
    let out = PyDict::new(py);
    out.set_item("x", column(py, (0..points).map(|i| map.place(i)[0])))?;
    out.set_item("y", column(py, (0..points).map(|j| map.place(j * points)[1])))?;
    out.set_item("z", map.z)?;
    out.set_item("axes", map.axes[..3].iter().map(|a| a.id).collect::<Vec<_>>())?;
    out.set_item("units", map.axes[..3].iter().map(|a| a.unit).collect::<Vec<_>>())?;
    out.set_item("condition", PyArray1::from_slice(py, &map.slice.condition).reshape([points, points])?)?;
    out.set_item("goes", PyArray1::from_slice(py, &map.slice.goes).reshape([points, points])?)?;
    out.set_item("acceleration_m_s2", PyArray1::from_slice(py, &map.slice.acceleration).reshape([points, points])?)?;
    out.set_item("rated_condition", map.limit)?;
    let figure = |quantity: &str| found.rows.iter().find(|r| r.quantity == quantity).map_or(f64::NAN, |r| r.value);
    out.set_item("reached_share", figure("workspace_reached") / 100.0)?;
    out.set_item("worst_condition", figure("workspace_condition"))?;
    out.set_item("above_rated_share", figure("workspace_above") / 100.0)?;
    out.set_item("least_acceleration_m_s2", figure("workspace_least_acceleration"))?;
    out.set_item("most_acceleration_m_s2", figure("workspace_most_acceleration"))?;
    Ok(out.unbind())
}

/// The catalogue parts the config names, as `sim-cli parts`: columns "part", "part_number", "count", "maker", "mass_kg" (of
/// all pieces, NaN where the catalogue has none), "table", "estimated" (lists of what the maker does not print), and with
/// a price list (`prices`, the text of a file part_number,price; else the one of `use_catalog(extra=...)`) "price" (of
/// all pieces, NaN where it is missing) and, where the list has the column, "co2_kg" (alike). `result["total"]`:
/// "mass_kg" of the parts that have one, "mass_missing", and with prices "price" (None where one is missing), "currency" and "price_missing", with CO2 "co2_kg" and "co2_missing".
#[pyfunction]
#[pyo3(signature = (config, *, prices=None, report=None, lang="en"))]
pub(super) fn parts(
    py: Python<'_>,
    config: &PyConfig,
    prices: Option<&str>,
    report: Option<&str>,
    lang: &str,
) -> PyResult<Py<PyDict>> {
    language(lang)?;
    let entry = config.entry;
    let tr = translations(lang, entry);
    let prices = prices.or(own_prices()).map(|text| {
        PriceList::parse(text)
            .map_err(|(line, key, arg)| PyValueError::new_err(format!("prices, line {line}: {}", tr.tr_arg(key, &arg))))
    });
    let prices = prices.transpose()?;
    let list = parts_list(entry, &config.base, &resolved(config)?).map_err(|e| config_error(entry, e))?;
    save(config, "report-parts", report::parts_blocks(&list, prices.as_ref(), &tr), true, lang, report)?;
    let out = PyDict::new(py);
    out.set_item("part", list.iter().map(|p| p.kind).collect::<Vec<_>>())?;
    out.set_item("part_number", list.iter().map(|p| p.name.clone()).collect::<Vec<_>>())?;
    out.set_item("count", column(py, list.iter().map(|p| p.count)))?;
    out.set_item("maker", list.iter().map(|p| p.maker()).collect::<Vec<_>>())?;
    out.set_item("mass_kg", column(py, list.iter().map(|p| p.mass_kg.unwrap_or(f64::NAN))))?;
    out.set_item("table", list.iter().map(|p| p.source()).collect::<Vec<_>>())?;
    out.set_item("estimated", list.iter().map(|p| p.estimated.clone()).collect::<Vec<_>>())?;
    let total = PyDict::new(py);
    total.set_item("mass_kg", list.iter().filter_map(|p| p.mass_kg).sum::<f64>())?;
    let unweighed = list.iter().filter(|p| p.mass_kg.is_none()).map(|p| p.name.clone());
    total.set_item("mass_missing", unweighed.collect::<Vec<_>>())?;
    if let Some(prices) = &prices {
        out.set_item("price", column(py, list.iter().map(|p| prices.of(p).unwrap_or(f64::NAN))))?;
        let sum = prices.total(&list);
        total.set_item("price", sum.as_ref().ok())?;
        total.set_item("currency", &prices.currency)?;
        total.set_item("price_missing", sum.err().unwrap_or_default())?;
        if prices.has_co2 {
            out.set_item("co2_kg", column(py, list.iter().map(|p| prices.co2_kg(p).unwrap_or(f64::NAN))))?;
            let sum = prices.co2_total(&list);
            total.set_item("co2_kg", sum.as_ref().ok())?;
            total.set_item("co2_missing", sum.err().unwrap_or_default())?;
        }
    }
    out.set_item("total", total)?;
    Ok(out.unbind())
}

/// The gearbox ratio (`key` "gearbox.ratio") or the pulley radius ("geometry.pulley_radius_m") from `low` to `high` (half to
/// twice the config's) in `count` values, each run on the cycle, as `sim-cli transmission`: columns "kind" ("sweep", "classic" for the
/// least torque per acceleration, "catalogue"), "value", "gearbox", "torque_per_acceleration", "inertia_ratio", "cycle_s",
/// "passes", "tightest_check" (or why the row did not run), "tightest_utilisation"; "classic", "best" and "torque_unit". With `gearboxes` (a
/// series) and a motor named in [parts], the catalogue's around the best ratio too.
#[pyfunction]
#[pyo3(signature = (config, *, key="gearbox.ratio", low=None, high=None, count=9, gearboxes=None))]
pub(super) fn transmission(
    py: Python<'_>,
    config: &PyConfig,
    key: &str,
    low: Option<f64>,
    high: Option<f64>,
    count: usize,
    gearboxes: Option<&str>,
) -> PyResult<Py<PyDict>> {
    if !["gearbox.ratio", "geometry.pulley_radius_m"].contains(&key) || !(2..=1000).contains(&count) {
        return Err(PyValueError::new_err("key: gearbox.ratio or geometry.pulley_radius_m; count: 2 to 1000"));
    }
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let refused = |e| config_error(entry, e);
    let named = Parts::of(&config.base).map_err(refused)?;
    let own = cfg.positive(key).map_err(refused)?;
    let range = (low.unwrap_or(own / 2.0), high.unwrap_or(own * 2.0), count);
    let snap = gearboxes.filter(|_| !named.motor.is_empty()).map(|series| (series, named.motor, named.supply));
    let found = py.detach(|| search::transmission_sweep(entry, &cfg, key, range, snap)).map_err(refused)?;
    let rows: Vec<(&str, &SweepRow)> = found
        .rows
        .iter()
        .map(|r| (if r.value == found.classic { "classic" } else { "sweep" }, r))
        .chain(found.snapped.iter().map(|r| ("catalogue", r)))
        .collect();
    let numbers = |f: fn(&SweepRow) -> f64| column(py, rows.iter().map(|(_, r)| f(r)));
    let out = PyDict::new(py);
    out.set_item("kind", rows.iter().map(|(kind, _)| *kind).collect::<Vec<_>>())?;
    out.set_item("value", numbers(|r| r.value))?;
    out.set_item("gearbox", rows.iter().map(|(_, r)| r.gearbox.clone()).collect::<Vec<_>>())?;
    out.set_item("torque_per_acceleration", numbers(|r| r.torque_per_acceleration))?;
    out.set_item("inertia_ratio", numbers(|r| r.inertia_ratio))?;
    out.set_item("cycle_s", numbers(|r| r.cycle_s))?;
    out.set_item("passes", rows.iter().map(|(_, r)| r.passes).collect::<Vec<_>>())?;
    out.set_item(
        "tightest_check",
        rows.iter().map(|(_, r)| r.tightest.map_or(r.refused, |t| t.0)).collect::<Vec<_>>(),
    )?;
    out.set_item("tightest_utilisation", numbers(|r| r.tightest.map_or(f64::NAN, |t| t.1)))?;
    out.set_item("classic", found.classic)?;
    out.set_item("best", found.best)?;
    // N on a machine of linear motors, as `sizing` says it.
    out.set_item("torque_unit", if (entry.build)(&cfg).is_ok_and(|m| m.motor_linear(0)) { "N" } else { "N m" })?;
    Ok(out.unbind())
}

/// One task (the text of a task file: pick and place in tool space, payload, target cycle time) on several machines, the
/// catalogue searched on each, as `sim-cli compare-kinematics`: `machines` are ids or `Config`s. Columns per machine:
/// "machine", "refused" (why the task cannot be mapped onto it, else ""), "meets", "passes", "motor", "gearbox",
/// "drive", "supply", "cost_kg", "cycle_s", "target_s", "energy_j", "tightest_check", "tightest_utilisation",
/// "thermal_utilisation", "following_error_m", "inertia_ratio", "passing", "tried" and "estimated".
#[pyfunction]
#[pyo3(signature = (task, machines, *, supply=None, vendor=None, series="", gearboxes=None, drives="paired", rank_by="cost"))]
pub(super) fn compare_kinematics(
    py: Python<'_>,
    task: &str,
    machines: Vec<Bound<'_, PyAny>>,
    supply: Option<&str>,
    vendor: Option<&str>,
    series: &str,
    gearboxes: Option<&str>,
    drives: &str,
    rank_by: &str,
) -> PyResult<Py<PyDict>> {
    let text = upgrade::read(Kind::Task, task.to_string(), "task");
    super::warn_upgrades(py)?;
    let task = Task::parse(&text).map_err(|e| PyValueError::new_err(format!("task: {e}")))?;
    let chosen: Vec<(&'static MachineEntry, Config)> = machines
        .iter()
        .map(|m| match m.extract::<String>() {
            Ok(id) => super::machine(&id).map(|entry| (entry, entry.config())),
            Err(_) => m.extract::<PyRef<PyConfig>>().map(|c| (c.entry, c.cfg.clone())).map_err(PyErr::from),
        })
        .collect::<PyResult<_>>()?;
    if chosen.is_empty() {
        return Err(PyValueError::new_err("machines: at least one"));
    }
    let drives: Drives = drives.parse().map_err(|_| PyValueError::new_err(format!("drives: {drives}")))?;
    let by = parse_ranking(rank_by)
        .filter(|by| by.iter().all(|(c, _)| *c != Criterion::Price))
        .ok_or_else(|| PyValueError::new_err(format!("rank_by: {rank_by}")))?;
    // As `sizing`: each machine at its own supply unless one, or a maker, is named.
    let maker = vendor.filter(|v| *v != "all");
    let at = |cfg: &Config| -> Vec<&'static str> {
        let own = Parts::of(cfg).map(|p| p.supply.to_string()).unwrap_or_default();
        let one = supply.or(Some(own.as_str()).filter(|s| !s.is_empty())).unwrap_or("400v");
        let every = supply.is_none() && vendor.is_some();
        let wanted = |s: &&'static str| (every || **s == *one) && maker.is_none_or(|v| vendor_of(s) == v);
        supplies().iter().copied().filter(wanted).collect()
    };
    if chosen.iter().any(|(_, cfg)| at(cfg).is_empty()) {
        return Err(PyValueError::new_err(format!("no supply of the catalogue: {supply:?}, vendor {vendor:?}")));
    }
    let options = Options { gearboxes, drives, ..Default::default() };
    let rows = py.detach(|| {
        let wanted = |article: &str| article.starts_with(series);
        search::compare_kinematics(&task, &chosen, &at, &wanted, &options, &by)
    });
    let best = |f: &dyn Fn(&sim_components::catalog::Candidate) -> String| -> Vec<String> {
        rows.iter().map(|r| r.best.as_ref().map_or(String::new(), f)).collect()
    };
    let numbers = |f: &dyn Fn(&sim_components::catalog::Candidate) -> f64| {
        column(py, rows.iter().map(|r| r.best.as_ref().map_or(f64::NAN, f)))
    };
    let figure = |f: &dyn Fn(&search::Figures) -> f64| numbers(&|c| c.figures.as_ref().map_or(f64::NAN, f));
    let tr = translations("en", MACHINES[0]);
    let refused = rows.iter().map(|r| r.refused.as_ref().map_or(String::new(), |e| tr.tr_arg(e.key, &e.detail)));
    let out = PyDict::new(py);
    out.set_item("machine", rows.iter().map(|r| r.machine.clone()).collect::<Vec<_>>())?;
    out.set_item("refused", refused.collect::<Vec<_>>())?;
    out.set_item("meets", rows.iter().map(|r| r.meets()).collect::<Vec<_>>())?;
    out.set_item("passes", rows.iter().map(|r| r.best.as_ref().is_some_and(|c| c.passes())).collect::<Vec<_>>())?;
    out.set_item("motor", best(&|c| c.article.to_string()))?;
    out.set_item("gearbox", best(&|c| c.gearbox.clone()))?;
    out.set_item("drive", best(&|c| c.drive.to_string()))?;
    out.set_item("supply", best(&|c| c.supply.to_string()))?;
    out.set_item("cost_kg", numbers(&|c| c.cost))?;
    out.set_item("cycle_s", figure(&|f| f.cycle_s))?;
    out.set_item("target_s", column(py, rows.iter().map(|r| r.target_s.unwrap_or(f64::NAN))))?;
    out.set_item("energy_j", figure(&|f| f.energy_j))?;
    out.set_item("tightest_check", best(&|c| c.tightest().map_or(c.refused, |t| t.0).to_string()))?;
    out.set_item("tightest_utilisation", numbers(&|c| c.tightest().map_or(f64::NAN, |t| t.1)))?;
    out.set_item("thermal_utilisation", figure(&|f| f.thermal))?;
    out.set_item("following_error_m", figure(&|f| f.following_error_m))?;
    out.set_item("inertia_ratio", figure(&|f| f.inertia_ratio))?;
    out.set_item("passing", rows.iter().map(|r| r.passing).collect::<Vec<_>>())?;
    out.set_item("tried", rows.iter().map(|r| r.tried).collect::<Vec<_>>())?;
    let estimated = |r: &search::KinematicsRow| {
        r.best.as_ref().and_then(|c| c.figures.as_ref()).map_or(Vec::new(), |f| f.estimated.clone())
    };
    out.set_item("estimated", rows.iter().map(estimated).collect::<Vec<_>>())?;
    Ok(out.unbind())
}

/// Per motor the largest velocity gain that keeps the phase and gain margin asked for at every pose of the cycle, as
/// `sim-cli tune`: columns "motor", "kp_before", "kp_after", "kv_before", "kv_after", "phase_before_deg", "gain_before_db",
/// "phase_after_deg", "gain_after_db" (the least over the poses), "met" and "lowered_together" (the gain had to go down
/// with all motors tuned); "all_met", "notches" (columns motor, frequency_hz, bandwidth_hz, gain_factor), "settings" (the
/// `path=value` words that make the tuned config) and "config". `notch=False` tries no notch filter.
#[pyfunction]
#[pyo3(signature = (config, *, phase_margin_deg=None, gain_margin_db=None, notch=true))]
pub(super) fn tune(
    py: Python<'_>,
    config: &PyConfig,
    phase_margin_deg: Option<f64>,
    gain_margin_db: Option<f64>,
    notch: bool,
) -> PyResult<Py<PyDict>> {
    let d = tuning::Targets::default();
    let targets = tuning::Targets {
        phase_margin_deg: phase_margin_deg.unwrap_or(d.phase_margin_deg),
        gain_margin_db: gain_margin_db.unwrap_or(d.gain_margin_db),
        notch,
    };
    if !(targets.phase_margin_deg.is_finite() && targets.gain_margin_db.is_finite()) {
        return Err(PyValueError::new_err("phase_margin_deg, gain_margin_db"));
    }
    let (entry, cfg) = (config.entry, config.cfg.clone());
    let refused = |e| config_error(entry, e);
    let found = py.detach(|| tuning::velocity_loops(entry, &cfg, &targets)).map_err(refused)?;
    let numbers = |f: fn(&tuning::MotorTuning) -> f64| column(py, found.motors.iter().map(f));
    let out = PyDict::new(py);
    out.set_item("motor", found.motors.iter().map(|m| m.id.clone()).collect::<Vec<_>>())?;
    out.set_item("kp_before", numbers(|m| m.before.kp))?;
    out.set_item("kp_after", numbers(|m| m.after.kp))?;
    out.set_item("kv_before", numbers(|m| m.before.kv))?;
    out.set_item("kv_after", numbers(|m| m.after.kv))?;
    out.set_item("phase_before_deg", numbers(|m| m.before_least.phase_deg))?;
    out.set_item("gain_before_db", numbers(|m| m.before_least.gain_db))?;
    out.set_item("phase_after_deg", numbers(|m| m.after_least.phase_deg))?;
    out.set_item("gain_after_db", numbers(|m| m.after_least.gain_db))?;
    out.set_item("met", found.motors.iter().map(|m| m.met).collect::<Vec<_>>())?;
    out.set_item("lowered_together", found.motors.iter().map(|m| m.lowered_in_joint_check).collect::<Vec<_>>())?;
    let notches = PyDict::new(py);
    let motors = found.notches.iter().map(|n| found.motors[n.motor].id.clone());
    notches.set_item("motor", motors.collect::<Vec<_>>())?;
    notches.set_item("frequency_hz", column(py, found.notches.iter().map(|n| n.frequency_hz)))?;
    notches.set_item("bandwidth_hz", column(py, found.notches.iter().map(|n| n.bandwidth_hz)))?;
    notches.set_item("gain_factor", column(py, found.notches.iter().map(|n| n.gain_factor)))?;
    out.set_item("notches", notches)?;
    out.set_item("all_met", found.met)?;
    out.set_item("settings", found.settings())?;
    let mut tuned = config.clone();
    for setting in found.settings() {
        tuned.set(&setting)?;
    }
    out.set_item("config", Py::new(py, tuned)?)?;
    Ok(out.unbind())
}

/// Per motor the drive settings of the config with the SINAMICS parameter that takes each and its value in that
/// parameter's unit, as `sim-cli parameters`: columns "motor", "key", "value", "unit", "parameter", "name",
/// "parameter_value" (NaN where none is known), "parameter_unit" and "basis". `family` ("s120" or "s210") where the config
/// names no drive. An aid for commissioning: check each number against the drive's own firmware version.
#[pyfunction]
#[pyo3(signature = (config, *, family=None))]
pub(super) fn parameters(py: Python<'_>, config: &PyConfig, family: Option<&str>) -> PyResult<Py<PyDict>> {
    let family = family
        .map(|text| Family::parse(text).ok_or_else(|| PyValueError::new_err(format!("family: {text}; s120 or s210"))))
        .transpose()?;
    let rows = list_resolved(config.entry, &config.base, &config.cfg, family).map_err(|e| {
        let (key, detail) = e.message();
        PyValueError::new_err(translations("en", config.entry).tr_arg(key, detail))
    })?;
    let out = PyDict::new(py);
    out.set_item("motor", rows.iter().map(|r| r.motor.clone()).collect::<Vec<_>>())?;
    out.set_item("key", rows.iter().map(|r| r.key).collect::<Vec<_>>())?;
    out.set_item("value", column(py, rows.iter().map(|r| r.value)))?;
    out.set_item("unit", rows.iter().map(|r| r.unit).collect::<Vec<_>>())?;
    out.set_item("parameter", rows.iter().map(|r| r.parameter.clone()).collect::<Vec<_>>())?;
    out.set_item("name", rows.iter().map(|r| r.name.clone()).collect::<Vec<_>>())?;
    out.set_item("parameter_value", column(py, rows.iter().map(|r| r.parameter_value.unwrap_or(f64::NAN))))?;
    out.set_item("parameter_unit", rows.iter().map(|r| r.parameter_unit.clone()).collect::<Vec<_>>())?;
    out.set_item("basis", rows.iter().map(|r| r.basis.name()).collect::<Vec<_>>())?;
    Ok(out.unbind())
}

/// The text of a config, machine, task, project or line file of an earlier version as this one has it, its comments kept,
/// and what changed, one sentence each (none: it is up to date), as `sim-cli upgrade` writes a file anew.
#[pyfunction]
pub(super) fn upgrade_text(text: &str) -> PyResult<(String, Vec<String>)> {
    let tr = translations("en", MACHINES[0]);
    let refused = |e: sim_core::ConfigError| PyValueError::new_err(tr.tr_arg(e.key(), e.detail()));
    let table: toml::Table =
        text.parse().map_err(|e: toml::de::Error| PyValueError::new_err(e.message().to_string()))?;
    let (text, changes) =
        upgrade::upgrade(Kind::of(&table), text).map_err(refused)?.unwrap_or((text.to_string(), Vec::new()));
    let said = changes.iter().map(|change| {
        let (key, detail) = change.message();
        tr.tr_arg(key, &detail)
    });
    Ok((text, said.collect()))
}
