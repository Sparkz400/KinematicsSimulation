//! Labelled recordings of faults, to train and to test a fault detection on (`sim-cli faults MACHINE --dataset DIR`). A machine is
//! drawn from the config's `[bounds]` (`Plan::draw`), runs its cycle healthy, and runs it again once per fault and severity with nothing
//! else changed. What is recorded is what the drives themselves have: the encoder's reading, not the shaft's angle; the current
//! sensors', not the winding's. A fault no reading shows is labelled as one: `Recorded::difference` is how far the run is from its healthy
//! twin. Runs of one draw are alike but for the fault, so a detector has to be tested on draws it was not trained on.

use crate::analysis::{bounds, check_cancelled, followed, on_all_cores, sampled, set_bounded};
use crate::inject::{FaultRow, fault_table};
use crate::sim::Sim;
use crate::{Command, CommandError};
use sim_core::testkit::Noise;
use sim_core::{Config, ConfigError, MachineEntry, files};
use std::fmt::Write;
use std::path::Path;
use toml::{Table, Value};

/// The longest a recording is where no time is given: two passes of the cycle, but no more than this, s.
const LONGEST_S: f64 = 60.0;
/// With `How::onset` a fault begins between these shares of the recording.
const ONSET: [f64; 2] = [0.2, 0.6];
/// Per motor the readings, by the ids `Sim::signal_infos` has for the true values.
pub const READINGS: [&str; 8] =
    ["angle_setpoint", "angle", "speed_command", "speed", "torque_command", "current", "voltage", "dc_link_voltage"];
/// A signal that stands still is compared with this share of its size instead of its range.
const STILL: f64 = 0.01;
/// The DC link rose above what the drive stands: it trips with or without `effects.drive_monitoring`.
pub const OVERVOLTAGE: &str = "dc-link-overvoltage";
/// Below this share of its range in every reading a fault does not show.
pub const UNSEEN: f64 = 1e-3;

#[derive(Debug, Clone)]
pub struct How {
    /// How many machines are drawn from the bounds.
    pub draws: usize,
    pub seed: u64,
    /// The samples' distance, s.
    pub sample_s: f64,
    /// How long each run is recorded, s; `None`: two passes of the healthy cycle.
    pub time_s: Option<f64>,
    /// Each fault is run at these shares of its severity.
    pub severities: Vec<f64>,
    /// Each fault begins somewhere within its run (`ONSET`) instead of being there from the start.
    pub onset: bool,
}

impl Default for How {
    fn default() -> Self {
        Self { draws: 10, seed: 1, sample_s: 1e-3, time_s: None, severities: vec![1.0], onset: false }
    }
}

pub struct Plan<'a> {
    entry: &'a MachineEntry,
    how: How,
    /// The healthy config, its parts resolved.
    base: Config,
    /// The faults to run, as entries of `[[fault]]`: those of the config, or where it has none all it takes.
    pub faults: Vec<Table>,
    /// The faults the machine knows and this config does not take, with why.
    pub left_out: Vec<FaultRow>,
    pub bounds: Vec<(String, f64, f64)>,
    /// Per draw a value of each of `bounds`.
    pub values: Vec<Vec<f64>>,
    pub time_s: f64,
    /// The samples' distance in whole steps of the simulation.
    every: u64,
    pub sample_s: f64,
    /// Id and unit of each column of `Recorded::rows`.
    pub columns: Vec<(String, String)>,
}

/// One recording. A healthy one has no part, the kind "healthy" and the severity 0.
pub struct Run {
    pub draw: usize,
    pub part: String,
    pub kind: String,
    pub severity: f64,
    pub start_s: f64,
    /// Refused where the drawn machine does not take the fault (or cannot be built).
    pub recorded: Result<Recorded, ConfigError>,
}

pub struct Recorded {
    pub rows: Vec<Vec<f64>>,
    /// What switched the drives off (a monitor's key, or `OVERVOLTAGE`), on which motor and when, s.
    pub tripped: Option<(&'static str, usize, f64)>,
    /// The column that differs most from the healthy run of the same draw, and by how much: the root mean square of the difference
    /// over the healthy signal's range.
    pub difference: Option<(usize, f64)>,
}

/// Adds what each drive reads now (`READINGS`).
pub fn readings(sim: &Sim, out: &mut Vec<f64>) {
    for (k, d) in sim.control.drives.iter().enumerate() {
        out.extend([
            d.position_setpoint,
            d.encoder(),
            d.speed_command,
            d.measured_speed(),
            d.torque_command,
            d.current + d.current_error,
            d.phase_voltage(sim.control.drive_params_of(k)),
            d.dc_voltage,
        ]);
    }
}

/// The bounds of a config, as (path, low, high), and per machine drawn from them a value of each.
pub type Drawn = (Vec<(String, f64, f64)>, Vec<Vec<f64>>);

/// `count` machines within the config's `[bounds]`, a Latin hypercube from `seed`.
pub fn drawn(entry: &MachineEntry, cfg: &Config, count: usize, seed: u64) -> Result<Drawn, ConfigError> {
    let bounds = followed(cfg, &crate::catalog::resolve(entry, cfg)?, &bounds(cfg)?);
    let values = sampled(&bounds, count, seed);
    Ok((bounds, values))
}

fn started(entry: &MachineEntry, cfg: &Config) -> Result<Sim, ConfigError> {
    let mut sim = Sim::new(entry, cfg)?;
    sim.command(Command::StartCycle).map_err(|e: CommandError| ConfigError::Invalid(e.key.into()))?;
    Ok(sim)
}

fn text(fault: &Table, key: &str) -> String {
    fault.get(key).and_then(Value::as_str).unwrap_or_default().to_string()
}

fn number(fault: &Table, key: &str, default: f64) -> f64 {
    fault.get(key).and_then(|v| v.as_float().or(v.as_integer().map(|i| i as f64))).unwrap_or(default)
}

impl<'a> Plan<'a> {
    pub fn new(entry: &'a MachineEntry, cfg: &Config, how: How) -> Result<Self, ConfigError> {
        let invalid = |what: &str| Err(ConfigError::Invalid(what.to_string()));
        if how.draws == 0 {
            return invalid("draws");
        }
        if how.severities.is_empty() || how.severities.iter().any(|s| !(*s > 0.0 && *s <= 1.0)) {
            return invalid("severities");
        }
        // The config as it is, its faults too, has to be one.
        Sim::new(entry, cfg)?;
        let resolved = crate::catalog::resolve(entry, cfg)?;
        let base = crate::diagnose::healthy(&resolved)?;
        let mut sim = started(entry, &base)?;
        let every = (how.sample_s / sim.dt).round();
        if !(1.0..1e9).contains(&every) {
            return invalid("sample_s");
        }
        let time_s = match how.time_s {
            Some(t) if t >= how.sample_s && t <= 3600.0 => t,
            Some(_) => return invalid("time_s"),
            None => {
                let (mut last, mut passes) = (sim.control.cycle_passes(), 0);
                while passes < 2 && sim.control.fault.is_none() && sim.time() < LONGEST_S {
                    if sim.step.is_multiple_of(1 << 12) {
                        check_cancelled();
                    }
                    sim.step();
                    passes += usize::from(sim.control.cycle_passes() != last);
                    last = sim.control.cycle_passes();
                }
                sim.time()
            }
        };
        let (mut faults, mut left_out) = (Vec::new(), Vec::new());
        for fault in resolved.array("fault").into_iter().flatten().filter_map(Value::as_table) {
            faults.push(fault.clone());
        }
        if faults.is_empty() {
            for row in fault_table(entry, &base)? {
                if row.refused.is_some() {
                    left_out.push(row);
                    continue;
                }
                let words = [("part", row.part), ("kind", row.kind)];
                faults.push(words.into_iter().map(|(k, v)| (k.to_string(), Value::String(v))).collect());
            }
        }
        let (bounds, values) = drawn(entry, cfg, how.draws, how.seed)?;
        let infos = sim.signal_infos();
        let unit = |id: &str| infos.iter().find(|s| s.id == id).map_or(String::new(), |s| s.unit.to_string());
        let mut columns = vec![("time".to_string(), "s".to_string())];
        for m in sim.machine.motors() {
            for reading in READINGS {
                let id = format!("motor.{}.{reading}", m.id);
                columns.push((id.clone(), unit(&id)));
            }
        }
        columns.push(("fault.severity".into(), String::new()));
        let (every, sample_s) = (every as u64, every * sim.dt);
        Ok(Self { entry, how, base, faults, left_out, bounds, values, time_s, every, sample_s, columns })
    }

    /// How many recordings a draw has.
    pub fn runs_per_draw(&self) -> usize {
        1 + self.faults.len() * self.how.severities.len()
    }

    fn record(&self, cfg: &Config) -> Result<Recorded, ConfigError> {
        let mut sim = started(self.entry, cfg)?;
        let samples = (self.time_s / self.sample_s).round() as usize;
        let (mut rows, mut tripped) = (Vec::with_capacity(samples + 1), None);
        for sample in 0..=samples {
            if sample > 0 {
                check_cancelled();
                (0..self.every).for_each(|_| sim.step());
            }
            let mut row = Vec::with_capacity(self.columns.len());
            row.push(sim.time());
            readings(&sim, &mut row);
            row.push(sim.injection.active().1);
            rows.push(row);
            if tripped.is_none() {
                let monitored = sim.control.fault.as_ref().map(|f| (f.monitor.key(), f.drive, f.time));
                let over = || sim.control.drives.iter().position(|d| d.tripped).map(|k| (OVERVOLTAGE, k, sim.time()));
                tripped = monitored.or_else(over);
            }
        }
        Ok(Recorded { rows, tripped, difference: None })
    }

    /// The recordings of draw `draw`: the healthy one, then each fault at each severity.
    pub fn draw(&self, draw: usize) -> Vec<Run> {
        let severities = &self.how.severities;
        let mut runs = on_all_cores(self.runs_per_draw(), |i| {
            let mut run = Run {
                draw,
                part: String::new(),
                kind: "healthy".into(),
                severity: 0.0,
                start_s: 0.0,
                recorded: Err(ConfigError::Invalid(String::new())),
            };
            let mut fault = None;
            if i > 0 {
                let mut entry = self.faults[(i - 1) / severities.len()].clone();
                (run.part, run.kind) = (text(&entry, "part"), text(&entry, "kind"));
                run.severity = number(&entry, "severity", 1.0) * severities[(i - 1) % severities.len()];
                run.start_s = number(&entry, "start_s", 0.0);
                if self.how.onset {
                    let place = (draw * self.runs_per_draw() + i) as u64;
                    let mut random = Noise(self.how.seed.wrapping_add(place).wrapping_mul(0x9E37_79B9_7F4A_7C15));
                    random.uniform();
                    run.start_s = self.time_s * (ONSET[0] + (ONSET[1] - ONSET[0]) * random.uniform());
                }
                entry.insert("severity".into(), run.severity.into());
                entry.insert("start_s".into(), run.start_s.into());
                fault = Some(entry);
            }
            run.recorded = self.config(draw, fault).and_then(|cfg| self.record(&cfg));
            run
        });
        let (healthy, others) = runs.split_first_mut().expect("the healthy run");
        if let Ok(healthy) = &healthy.recorded {
            for recorded in others.iter_mut().filter_map(|r| r.recorded.as_mut().ok()) {
                recorded.difference = self.difference(&healthy.rows, &recorded.rows);
            }
        }
        runs
    }

    /// The machine of draw `draw`, with sensor noise of its own (the same in all runs of the draw), and the fault.
    fn config(&self, draw: usize, fault: Option<Table>) -> Result<Config, ConfigError> {
        let mut cfg = self.base.clone();
        for ((path, ..), value) in self.bounds.iter().zip(&self.values[draw]) {
            set_bounded(&mut cfg, path, *value)?;
        }
        // (Drive k takes the seed + k.)
        let motors = (self.columns.len() - 2) / READINGS.len();
        set_bounded(&mut cfg, "drive.noise_seed", ((self.how.seed % (1 << 32)) as usize + draw * motors) as f64)?;
        if let Some(fault) = fault {
            // (As text: a config need not have the key.)
            let list = Value::Array(vec![Value::Table(fault)]);
            crate::set_config_text(self.entry, &mut cfg, &format!("fault = {list}"))?;
        }
        Ok(cfg)
    }

    fn difference(&self, healthy: &[Vec<f64>], faulty: &[Vec<f64>]) -> Option<(usize, f64)> {
        // (Not the time, nor the label.)
        (1..self.columns.len() - 1)
            .map(|c| {
                let (mut low, mut high, mut sum) = (f64::INFINITY, f64::NEG_INFINITY, 0.0);
                for (a, b) in healthy.iter().zip(faulty) {
                    (low, high) = (low.min(a[c]), high.max(a[c]));
                    sum += (b[c] - a[c]).powi(2);
                }
                let off = (sum / healthy.len() as f64).sqrt();
                let scale = (high - low).max(STILL * low.abs().max(high.abs()));
                (c, if off == 0.0 { 0.0 } else { off / scale })
            })
            .max_by(|a, b| a.1.total_cmp(&b.1))
    }

    /// Writes the dataset into the new or empty folder `folder`: `runs.csv` with a line per recording (its labels, and the values its
    /// machine was drawn with), `runs/00000.csv` and on, and `dataset.toml` with what it was made with (`made`), the columns and the
    /// faults left out. `told` hears of each draw that is done.
    pub fn write(&self, folder: &Path, made: Table, mut told: impl FnMut(usize)) -> Result<Written, ConfigError> {
        let failed = |path: &Path, e: std::io::Error| {
            ConfigError::Part("error-dataset-write", format!("{}: {e}", path.display()))
        };
        files::create_dir_all(folder).map_err(|e| failed(folder, e))?;
        if !files::entries(folder).map_err(|e| failed(folder, e))?.is_empty() {
            return Err(ConfigError::Part("error-dataset-folder", folder.display().to_string()));
        }
        files::create_dir_all(folder.join("runs")).map_err(|e| failed(folder, e))?;
        let save = |path: &Path, text: &str| files::write_atomic(path, text).map_err(|e| failed(path, e));
        save(&folder.join("dataset.toml"), &self.about(made))?;
        let head: Vec<String> = self.columns.iter().map(|(id, unit)| format!("{id}[{unit}]")).collect();
        let mut table = String::from(
            "run,file,draw,part,kind,severity,start_s,tripped_by,tripped_motor,tripped_s,difference,most_in,refused",
        );
        self.bounds.iter().for_each(|(path, ..)| _ = write!(table, ",{path}"));
        table.push('\n');
        let mut done = Written::default();
        let motors: Vec<&str> = self.columns[1..self.columns.len() - 1]
            .iter()
            .step_by(READINGS.len())
            .map(|(id, _)| &id["motor.".len()..id.len() - READINGS[0].len() - 1])
            .collect();
        for draw in 0..self.how.draws {
            for run in self.draw(draw) {
                let file = format!("runs/{:05}.csv", done.runs);
                let labels = format!("{draw},{},{},{},{}", run.part, run.kind, run.severity, run.start_s);
                let mut trip = [String::new(), String::new(), String::new()];
                let (mut most, mut refused, mut named) = ([String::new(), String::new()], String::new(), file.as_str());
                match &run.recorded {
                    Ok(recorded) => {
                        let mut csv = head.join(",");
                        csv.push('\n');
                        for row in &recorded.rows {
                            for (i, v) in row.iter().enumerate() {
                                _ = write!(csv, "{}{v:.9e}", if i == 0 { "" } else { "," });
                            }
                            csv.push('\n');
                        }
                        save(&folder.join(&file), &csv)?;
                        if let Some((monitor, motor, time)) = recorded.tripped {
                            trip = [monitor.into(), motors[motor].into(), time.to_string()];
                        }
                        if let Some((column, share)) = recorded.difference {
                            most = [share.to_string(), self.columns[column].0.clone()];
                            done.unseen += usize::from(share < UNSEEN);
                        }
                    }
                    Err(e) => {
                        (named, done.refused) = ("", done.refused + 1);
                        refused = format!("\"{}: {}\"", e.key(), e.detail().replace('"', "\"\""));
                    }
                }
                _ = write!(table, "{},{named},{labels},{},{},{refused}", done.runs, trip.join(","), most.join(","));
                self.values[draw].iter().for_each(|v| _ = write!(table, ",{v}"));
                table.push('\n');
                done.runs += 1;
            }
            // (After each draw, so that what is there is a dataset if the rest is broken off.)
            save(&folder.join("runs.csv"), &table)?;
            told(draw + 1);
        }
        Ok(done)
    }

    /// `dataset.toml`.
    fn about(&self, made: Table) -> String {
        let row = |cells: &[(&str, Value)]| {
            Value::Table(cells.iter().map(|(k, v)| (k.to_string(), v.clone())).collect::<Table>())
        };
        let list = |rows: Vec<Value>| Value::Array(rows);
        let how = &self.how;
        let mut out = Table::new();
        out.insert("draws".into(), (how.draws as i64).into());
        out.insert("runs_per_draw".into(), (self.runs_per_draw() as i64).into());
        out.insert("seed".into(), Value::String(how.seed.to_string()));
        out.insert("time_s".into(), self.time_s.into());
        out.insert("sample_s".into(), self.sample_s.into());
        out.insert("severities".into(), Value::Array(how.severities.iter().map(|s| (*s).into()).collect()));
        out.insert("onset".into(), how.onset.into());
        let columns =
            self.columns.iter().map(|(id, unit)| row(&[("id", id.as_str().into()), ("unit", unit.as_str().into())]));
        out.insert("column".into(), list(columns.collect()));
        out.insert("fault".into(), list(self.faults.iter().cloned().map(Value::Table).collect()));
        let left_out = self.left_out.iter().map(|r| {
            let why = r.refused.as_ref().map_or(String::new(), |(key, detail)| format!("{key}: {detail}"));
            row(&[("part", r.part.as_str().into()), ("kind", r.kind.as_str().into()), ("reason", why.into())])
        });
        out.insert("left_out".into(), list(left_out.collect()));
        let drawn = self.bounds.iter().map(|(path, low, high)| {
            row(&[("path", path.as_str().into()), ("low", (*low).into()), ("high", (*high).into())])
        });
        out.insert("drawn".into(), list(drawn.collect()));
        out.insert("made_with".into(), Value::Table(made));
        out.to_string()
    }
}

/// How many recordings there are, how many of them the drawn machine refused, and how many faults no reading shows (`UNSEEN`).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Written {
    pub runs: usize,
    pub refused: usize,
    pub unseen: usize,
}
