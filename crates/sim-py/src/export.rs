//! `export`: the machine, its cycle or its results for other programs, as `sim-cli export` has it.

use super::design::language;
use super::{PyConfig, analyze, insight, path_instead, run, signals, verdicts};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList, PyString};
use sim_components::export::{ENDINGS, file, xlsx};
use sim_machines::translations;
use std::collections::HashMap;

/// Writes the machine, its cycle or its results for another program, as `sim-cli export`: by the ending .xlsx (`analyze`,
/// `verdicts`, `parts` and `run`, a sheet each), .3mf, .xml (MuJoCo), .urdf, .zip (a ROS 2 package), .yaml (a ROS 2
/// JointTrajectory), .src (KRL), .mod (RAPID) or .nc, .ngc, .gcode. `path` (the text of a path or program, `path_file` its
/// name) goes in place of the cycle; `time` and `every` are `run`'s, for .xlsx alone. ValueError says what the format cannot hold.
#[pyfunction]
#[pyo3(signature = (config, out, *, path=None, path_file=None, time_optimal=false, time=None, every=None, lang="en"))]
#[allow(clippy::too_many_arguments)]
pub(super) fn export(
    py: Python<'_>,
    config: &PyConfig,
    out: std::path::PathBuf,
    path: Option<&str>,
    path_file: Option<&str>,
    time_optimal: bool,
    time: Option<f64>,
    every: Option<i64>,
    lang: &str,
) -> PyResult<()> {
    language(lang)?;
    let name = out.to_string_lossy().into_owned();
    let cfg = path_instead(config.entry, config.cfg.clone(), path, path_file, time_optimal)?;
    let tr = translations(lang, config.entry);
    let bytes = if name.to_ascii_lowercase().ends_with(".xlsx") {
        workbook(py, &PyConfig { cfg, ..config.clone() }, time.unwrap_or(2.0), every.unwrap_or(16), lang)?
    } else {
        if time.is_some() || every.is_some() {
            return Err(PyValueError::new_err("time and every go with .xlsx alone"));
        }
        py.detach(|| file(&name, config.entry, &cfg, &tr))
            .ok_or_else(|| PyValueError::new_err(format!("{name}: .xlsx, {}", ENDINGS.join(", "))))?
            .map_err(|e| PyValueError::new_err(tr.tr_arg(e.key(), e.detail())))?
    };
    // A zip without its 64-bit extension tells sizes in 32 bits.
    if u32::try_from(bytes.len()).is_err() {
        return Err(PyValueError::new_err("the workbook would be above 4 GB; a higher `every` makes it smaller"));
    }
    sim_core::files::write_atomic(&out, bytes).map_err(|e| PyValueError::new_err(e.to_string()))
}

fn workbook(py: Python<'_>, config: &PyConfig, time: f64, every: i64, lang: &str) -> PyResult<Vec<u8>> {
    let signals = signals(py, config)?;
    let list = |key: &str| signals.bind(py).get_item(key)?.map_or(Ok(Vec::new()), |v| v.extract::<Vec<String>>());
    let units: HashMap<String, String> = list("id")?.into_iter().zip(list("unit")?).collect();
    let tables = [
        ("analyze", analyze(py, config, None, None, None, false, false)?),
        ("verdicts", verdicts(py, config, false, None, 1, false, None, None, false, false)?),
        ("parts", insight::parts(py, config, None, None, lang)?),
        ("run", run(py, config, true, None, None, None, None, false, time, every, None)?),
    ];
    let sheets = tables.iter().map(|(name, table)| sheet(name, table.bind(py), &units));
    Ok(xlsx::write(&sheets.collect::<PyResult<Vec<_>>>()?))
}

/// A dict of columns as a sheet; what is no column (the parts' "total") is left out.
fn sheet(name: &str, table: &Bound<'_, PyDict>, units: &HashMap<String, String>) -> PyResult<xlsx::Sheet> {
    let mut rows = vec![Vec::new()];
    for (key, column) in table.iter() {
        if column.is_instance_of::<PyDict>() {
            continue;
        }
        let key: String = key.extract()?;
        let unit = units.get(&key).filter(|u| !u.is_empty()).map(|u| format!(" [{u}]")).unwrap_or_default();
        let at = rows[0].len();
        rows[0].push(xlsx::Cell::Text(key + &unit));
        // An array's own list has Python's numbers, which are read far quicker than numpy's.
        let column = if column.hasattr("tolist")? { column.call_method0("tolist")? } else { column };
        for (k, value) in column.try_iter()?.enumerate() {
            if rows.len() < k + 2 {
                rows.push(vec![xlsx::Cell::Empty; at]);
            }
            rows[k + 1].push(cell(&value?)?);
        }
    }
    Ok(xlsx::Sheet { name: name.into(), rows })
}

fn cell(value: &Bound<'_, PyAny>) -> PyResult<xlsx::Cell> {
    use xlsx::Cell::{Empty, Number, Text};
    Ok(if value.is_none() {
        Empty
    } else if let Ok(text) = value.cast::<PyString>() {
        Text(text.to_string())
    } else if let Ok(list) = value.cast::<PyList>() {
        Text(list.iter().map(|v| v.to_string()).collect::<Vec<_>>().join("; "))
    } else if value.is_instance_of::<pyo3::types::PyBool>() {
        Text(value.to_string())
    } else {
        value
            .extract::<f64>()
            .map_or_else(|_| Text(value.to_string()), |v| if v.is_finite() { Number(v) } else { Empty })
    })
}
