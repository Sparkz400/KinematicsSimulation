//! The scopes: what they show of the history, the export of it, and the runs kept for comparing.

use super::*;
use crate::numbers;
use crate::runs::{Channel, Quantity, RunKind, plot_line};
use sim_components::Sim;
use sim_core::{MotorInfo, SignalInfo};

pub struct ScopeLine {
    /// Index into the signal list.
    pub signal: usize,
    /// A setpoint or command, drawn dashed in the colour of the actual value it belongs to.
    pub reference: bool,
}

/// One scope: one quantity for every axis or motor, actual values together with their setpoints.
pub struct Scope {
    pub quantity_key: String,
    pub unit: String,
    pub lines: Vec<ScopeLine>,
    pub visible: bool,
}

/// What a trace did inside the visible time window.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Stats {
    pub min: f64,
    pub max: f64,
    pub rms: f64,
}

/// What the scopes show: which history, how much of it had come, whether it is the frozen one and how long the window
/// is (`Model::view_key`).
pub(super) type ViewKey = (u64, u64, u64, u64);

/// One plot of the run comparison: one quantity of every shown run, and each run's difference from the reference
/// (`RunStore::against_reference`).
pub struct RunPlot {
    pub quantity: Quantity,
    /// The quantity with its unit.
    pub title: String,
    pub lines: Vec<RunLine>,
    pub differences: Vec<RunLine>,
}

/// One line of a `RunPlot`: of which run (its place in the store) and motor (its colour), named, and its points.
pub struct RunLine {
    pub run: usize,
    pub motor: usize,
    pub name: String,
    pub points: Vec<[f64; 2]>,
}

/// The quantity a setpoint or command belongs to: "position-setpoint" is drawn with "position".
fn actual_quantity(quantity_key: &str) -> Option<&str> {
    quantity_key.strip_suffix("-setpoint").or_else(|| quantity_key.strip_suffix("-command"))
}

/// The scopes follow from the signal list alone: one per quantity, in order of first appearance,
/// with setpoints and commands joined to the quantity they ask for.
pub(super) fn scopes_for(signals: &[SignalInfo]) -> Vec<Scope> {
    const SHOWN_AT_START: [&str; 4] =
        ["quantity-position", "quantity-following-error", "quantity-speed", "quantity-torque"];
    let mut scopes: Vec<Scope> = Vec::new();
    for (i, signal) in signals.iter().enumerate().filter(|(_, s)| s.id != "time") {
        let actual = actual_quantity(&signal.quantity_key)
            .filter(|a| signals.iter().any(|s| s.quantity_key == *a && s.unit == signal.unit));
        let key = actual.unwrap_or(&signal.quantity_key);
        let line = ScopeLine { signal: i, reference: actual.is_some() };
        match scopes.iter_mut().find(|s| s.quantity_key == key && s.unit == signal.unit) {
            Some(scope) => scope.lines.push(line),
            None => scopes.push(Scope {
                quantity_key: key.into(),
                unit: signal.unit.clone(),
                lines: vec![line],
                visible: SHOWN_AT_START.contains(&key),
            }),
        }
    }
    scopes
}

/// A factor and an SI prefix that bring a value of this size into a readable range:
/// 0.00004 m reads as 40 µm.
pub fn display_scale(peak: f64, unit: &str) -> (f64, &'static str) {
    // Only plain SI units take a prefix: not %, 1/h, deg or rpm.
    const PREFIXED: [&str; 17] = [
        "m", "s", "N", "W", "V", "A", "J", "Hz", "rad", "N m", "m/s", "m/s2", "m/s²", "rad/s", "rad/s2", "rad/s²",
        "N m/rad",
    ];
    match peak {
        _ if !PREFIXED.contains(&unit) || peak == 0.0 || !peak.is_finite() => (1.0, ""),
        p if p < 1e-3 => (1e6, "µ"),
        p if p < 0.1 => (1e3, "m"),
        p if p >= 1e4 => (1e-3, "k"),
        _ => (1.0, ""),
    }
}

impl Model {
    /// Freezing keeps the traces in the window as they are for a closer look; the simulation runs on.
    pub fn set_frozen(&mut self, frozen: bool) {
        self.freezes += 1;
        self.frozen = frozen.then(|| self.history.tail(self.window_start(&self.history)));
    }

    /// The first sample of `rows` in the scopes' window: the last `window_s` seconds.
    fn window_start(&self, rows: &History) -> usize {
        rows.first_at(rows.back().map_or(0.0, |last| last[0] - self.window_s))
    }

    /// The rows the scopes show: the last `window_s` seconds of the live or the frozen history.
    pub fn visible_rows(&self) -> impl DoubleEndedIterator<Item = &[f64]> + ExactSizeIterator + Clone {
        let rows = self.frozen.as_ref().unwrap_or(&self.history);
        rows.iter().skip(self.window_start(rows))
    }

    /// What the scopes show, as a key for caches: the frozen window or the live history's newest sample, and the
    /// window's length.
    pub(crate) fn view_key(&self) -> ViewKey {
        let rows = self.frozen.as_ref().unwrap_or(&self.history);
        (rows.id(), rows.pushed(), self.freezes, self.window_s.to_bits())
    }

    /// A signal over the scopes' window: its points for a plot and what it did there, worked out from what has come
    /// since the last frame (`Thinned`) and only for the signals asked for.
    pub fn trace(&self, signal: usize) -> Arc<ScopeTrace> {
        let key = self.view_key();
        let mut cache = self.cache();
        let (kept, trace, thinned) = cache.traces.entry(signal).or_default();
        if *kept != key {
            let rows = self.frozen.as_ref().unwrap_or(&self.history);
            *trace = match signal < self.session.signals.len() {
                true => Arc::new(thinned.trace(rows, signal, self.window_start(rows))),
                false => Arc::default(),
            };
            *kept = key;
        }
        trace.clone()
    }

    /// What a signal did in the scopes' window.
    pub fn stats(&self, signal: usize) -> Option<Stats> {
        self.trace(signal).stats
    }

    /// Original times and values for a zoomed plot, without cloning
    /// the wide history or recomputing a formula in the interface.
    pub fn scope_detail(&self, line: crate::scope_math::LineOf, view: [f64; 2]) -> Option<ScopeTrace> {
        use crate::scope_math::LineOf;
        match line {
            LineOf::Formula(i) => self.math.worked(i)?.detail(view),
            LineOf::Signal(signal) => {
                let rows = self.frozen.as_ref().unwrap_or(&self.history);
                let from = self.window_start(rows);
                ScopeTrace::detail(
                    rows.len() - from,
                    view,
                    |t| rows.first_at(t).saturating_sub(from),
                    |i| {
                        let row = rows.get(from + i).expect("sample in the window");
                        [row[0], row.get(signal).copied().unwrap_or(f64::NAN)]
                    },
                )
            }
        }
    }

    /// Writes what the scopes show (every signal, the visible time window) as CSV, in the background: a minute of the
    /// six-axis arm is some hundred megabytes of text. The message comes with `poll`.
    pub fn export_traces(&mut self, path: &std::path::Path) {
        let mut header: Vec<String> = self.session.signals.iter().map(|s| format!("{}[{}]", s.id, s.unit)).collect();
        let mut formulas = Vec::new();
        for formula in &self.math.formulas {
            let Ok(parsed) = formula.parse(&self.session.signals) else { continue };
            // What parts the columns or ends the line has no place in a name.
            let name = formula.name.replace([',', ';', '"', '\n', '\r', '\t'], " ");
            header.push(format!("{name}[{}]", parsed.unit));
            formulas.push(parsed);
        }
        let (path, rows, comma) = (path.to_path_buf(), self.shown_rows(), self.units.comma);
        self.write_in_background(move || {
            use std::io::Write;
            let own: Vec<Vec<f64>> = formulas.iter().map(|f| f.over(&rows)).collect();
            let write = || -> std::io::Result<()> {
                sim_core::files::write_atomic_with(&path, |file| {
                    let mut file = std::io::BufWriter::new(file);
                    writeln!(file, "{}", numbers::csv_row(header.join(","), comma, true))?;
                    for (i, row) in rows.iter().enumerate() {
                        let values = row.iter().chain(own.iter().map(|column| &column[i]));
                        let cell = |v: &f64| if v.is_finite() { format!("{v:.9e}") } else { String::new() };
                        let cells: Vec<String> = values.map(cell).collect();
                        writeln!(file, "{}", numbers::csv_row(cells.join(","), comma, false))?;
                    }
                    file.flush()
                })
            };
            match write() {
                Ok(()) => Ok(("ui-exported", path.display().to_string())),
                Err(e) => Err(("ui-export-failed", format!("{}: {e}", path.display()))),
            }
        });
    }

    // ---------------------------------------------------------------------------------------
    // Runs

    /// The first and the last time the scopes show.
    pub fn scopes_span(&self) -> Option<(f64, f64)> {
        let rows = self.frozen.as_ref().unwrap_or(&self.history);
        let first = rows.iter().nth(self.window_start(rows))?[0];
        rows.back().map(|last| (first, last[0]))
    }

    /// The rows of the scopes' window (live or frozen), to keep or to write.
    pub(crate) fn shown_rows(&self) -> History {
        let rows = self.frozen.as_ref().unwrap_or(&self.history);
        rows.tail(self.window_start(rows))
    }

    /// Keeps what the scopes show (the live or frozen window) as a run.
    pub fn keep_live(&mut self) {
        let rows = self.shown_rows();
        let end = rows.back().map_or(0.0, |row| row[0]);
        let label = format!(
            "{} · {} · {end:.1} s",
            self.tr.tr(RunKind::Live.key()),
            config_label(self.entry, &self.config, &self.tr),
        );
        let of = (self.session.signals.clone(), self.session.motors.clone());
        self.keep_run(label, RunKind::Live, rows, of, self.config.clone());
    }

    /// Keeps `rows` of a session of this machine, with its signals and motors, as a run named `label`, with what the
    /// machine of `config` says about its motors and resonances (`Run::rated`): in the background, a minute of every
    /// signal is a hundred megabytes.
    pub fn keep_run(
        &mut self,
        label: String,
        kind: RunKind,
        rows: History,
        (signals, motors): (Vec<SignalInfo>, Vec<MotorInfo>),
        config: Config,
    ) {
        let entry = self.entry;
        self.run_jobs.push(Job::soon(move |_| {
            let run = Run::from_rows(label, kind, entry.id, signals, &motors, rows.iter());
            Ok(match Sim::new(entry, &config) {
                Ok(mut sim) => run.rated(&mut sim),
                Err(_) => run,
            })
        }));
        self.take_written();
    }

    /// Records the configured cycle of another config as a run, in the background: the config shown, or the config or
    /// machine file `file` (of any machine), with each of `assignments` applied as `sim-cli --set` does (separated by
    /// `;` or new lines), e.g. another motor through `parts.motor = "1FK2208-4AF"` or another gain. A file or an
    /// assignment that is refused is said, and nothing runs.
    pub fn record_run(&mut self, assignments: &str, file: &str) {
        let (shown, config, tr) = (self.entry, self.config.clone(), self.tr.clone());
        let (assignments, file) = (assignments.to_string(), file.trim().to_string());
        self.run_jobs.push(Job::spawn(move |_| {
            let (entry, mut config) = if file.is_empty() { (shown, config) } else { config_of(shown, &file)? };
            for assignment in assignments.split([';', '\n']).map(str::trim).filter(|a| !a.is_empty()) {
                sim_components::set_config_text(entry, &mut config, assignment).map_err(refusal)?;
            }
            cycle_run(entry, &config, &tr)
        }));
    }

    /// Runs still being recorded.
    pub fn recording_runs(&self) -> bool {
        !self.run_jobs.is_empty()
    }

    /// The shown runs per quantity of `Quantity::ALL` that one of them has (see `RunPlot`), in the chosen units.
    pub fn run_plots(&self) -> Arc<Vec<RunPlot>> {
        let key = (self.runs.version(), self.units, self.lang);
        let mut cache = self.cache();
        if let Some((kept, plots)) = &cache.run_plots
            && *kept == key
        {
            return plots.clone();
        }
        let plots = Arc::new(self.worked_out_run_plots());
        cache.run_plots = Some((key, plots.clone()));
        plots
    }

    fn worked_out_run_plots(&self) -> Vec<RunPlot> {
        let reference = self.runs.reference();
        let mut plots = Vec::new();
        for quantity in Quantity::ALL {
            let (factor, unit) = self.units.scale(quantity.unit());
            let scaled = |values: &[f64], time: &[f64]| plot_line(time.len(), |n| [time[n], values[n] * factor]);
            let mut lines = Vec::new();
            let mut differences = Vec::new();
            for (i, run) in self.runs.iter().enumerate().filter(|(i, _)| self.runs.shown(*i)) {
                for channel in run.channels().into_iter().filter(|c| c.quantity == quantity) {
                    let Some(values) = run.channel(channel) else { continue };
                    let name = self.run_line_name(run, channel);
                    lines.push(RunLine {
                        run: i,
                        motor: channel.motor,
                        name: name.clone(),
                        points: scaled(&values, run.time()),
                    });
                    if let Some(aligned) =
                        self.runs.against_reference(i, channel).filter(|_| self.runs.shown(reference))
                    {
                        differences.push(RunLine {
                            run: i,
                            motor: channel.motor,
                            name,
                            points: scaled(&aligned.difference, &aligned.time),
                        });
                    }
                }
            }
            if !lines.is_empty() {
                let title = format!("{} [{unit}]", self.tr.tr(quantity.key()));
                plots.push(RunPlot { quantity, title, lines, differences });
            }
        }
        plots
    }

    /// "Motor A · run label" for a line of a run, or the run's label alone for the tool's error.
    fn run_line_name(&self, run: &Run, channel: Channel) -> String {
        match channel.quantity {
            Quantity::ToolError if run.tool_error_is_motor_side() => {
                format!("{} · {}", run.label, self.tr.tr("ui-run-motor-side"))
            }
            Quantity::ToolError => run.label.clone(),
            _ => {
                let id = format!("motor.{}.{}", run.motors[channel.motor], channel.quantity.signal().unwrap_or(""));
                let owner = run.signals.iter().find(|s| s.id == id).map_or(String::new(), |s| s.owner_key.clone());
                format!("{} · {}", self.tr.tr(&owner), run.label)
            }
        }
    }

    /// The key figures of the kept runs side by side (`runs::Figures`): one column per run, the reference marked, then
    /// one column per other run with its value less the reference's ("Δ label"; for the verdicts, the failed checks
    /// less the reference's), in the chosen units. `None` with no run kept.
    pub fn runs_table(&self) -> Option<Table> {
        if self.runs.is_empty() {
            return None;
        }
        let tr = |key: &str| self.tr.tr(key).to_string();
        let figures: Vec<_> = self.runs.iter().map(Run::figures).collect();
        let mut header = vec![tr("ui-analysis-figure")];
        for (i, run) in self.runs.iter().enumerate() {
            let mark =
                if i == self.runs.reference() { format!(" ({})", tr("ui-run-reference")) } else { String::new() };
            header.push(format!("{}{mark}", run.label));
        }
        let reference = self.runs.reference();
        let others: Vec<usize> = (0..self.runs.len()).filter(|i| *i != reference).collect();
        header.extend(others.iter().map(|&i| format!("Δ {}", self.runs.get(i).map_or("", |r| r.label.as_str()))));
        let mut table = vec![header];
        let cell = |value: Option<f64>| value.map_or(String::new(), short);
        let signed = |d: f64| if d > 0.0 { format!("+{}", short(d)) } else { short(d) };
        // A row of numbers: each run's value, then each other run's less the reference's.
        let row = |table: &mut Table, label: String, values: Vec<Option<f64>>| {
            let differences = others.iter().map(|&i| match (values[i], values[reference]) {
                (Some(value), Some(of_reference)) => signed(value - of_reference),
                _ => String::new(),
            });
            table.push([vec![label], values.iter().map(|v| cell(*v)).collect(), differences.collect()].concat());
        };
        row(&mut table, tr("ui-analysis-duration"), figures.iter().map(|f| Some(f.duration)).collect());
        let failed = |i: usize| figures[i].verdicts.map(|(_, failed)| failed as f64);
        let verdicts =
            figures.iter().map(|f| f.verdicts.map_or(String::new(), |(ok, failed)| format!("{ok} / {failed}")));
        let failed_more =
            others.iter().map(|&i| failed(i).zip(failed(reference)).map_or(String::new(), |(a, b)| signed(a - b)));
        table.push([vec![tr("ui-run-verdicts")], verdicts.collect(), failed_more.collect()].concat());
        let motors = figures.iter().map(|f| f.motors.len()).max().unwrap_or(0);
        let (speed, speed_unit) = self.units.scale("rad/s");
        for k in 0..motors {
            let name = self
                .runs
                .iter()
                .find_map(|run| {
                    let id = format!("motor.{}.torque", run.motors.get(k)?);
                    run.signals.iter().find(|s| s.id == id).map(|s| tr(&s.owner_key))
                })
                .unwrap_or_else(|| format!("{}", k + 1));
            // A linear motor's numbers are in N, m/s and m.
            let linear = self.session.motor_linear.get(k).copied().unwrap_or(false);
            let (speed, speed_unit) = if linear { (1.0, "m/s".to_string()) } else { (speed, speed_unit.clone()) };
            let length = if linear { "m" } else { "rad" };
            let rows: [(&str, String, fn(&crate::runs::MotorFigures) -> Option<f64>, f64); 8] = [
                ("ui-analysis-peak-torque", "N m".into(), |m| Some(m.peak_torque), 1.0),
                ("ui-analysis-rms-torque", "N m".into(), |m| Some(m.rms_torque), 1.0),
                ("ui-run-peak-speed", speed_unit, |m| Some(m.peak_speed), speed),
                ("ui-run-peak-error", length.into(), |m| Some(m.peak_error), 1.0),
                ("ui-run-rms-error", length.into(), |m| Some(m.rms_error), 1.0),
                ("ui-run-thermal-use", "%".into(), |m| m.utilisation.map(|u| u.0), 100.0),
                ("ui-run-peak-use", "%".into(), |m| m.utilisation.map(|u| u.1), 100.0),
                ("ui-run-energy", "J".into(), |m| m.energy, 1.0),
            ];
            for (key, unit, value, factor) in rows {
                let cells = figures.iter().map(|f| f.motors.get(k).and_then(value).map(|v| v * factor));
                // The unit, unless the label has it already (the torques' are the analysis tables').
                let label = tr(key);
                let label = if label.contains('[') { label } else { format!("{label} [{unit}]") };
                let label = if linear { label.replace("[N m]", "[N]") } else { label };
                row(&mut table, format!("{name} · {label}"), cells.collect());
            }
        }
        let (length, length_unit) = self.units.scale("m");
        for (key, value) in [
            ("ui-run-tool-error-peak", figures.iter().map(|f| f.tool_error_peak).collect::<Vec<_>>()),
            ("ui-run-tool-error-rms", figures.iter().map(|f| f.tool_error_rms).collect()),
        ] {
            // A run without setpoint signals has only the drives' following error: its values get a row of their own.
            let side: Vec<bool> = self.runs.iter().map(Run::tool_error_is_motor_side).collect();
            for motor_side in [false, true] {
                let values: Vec<Option<f64>> =
                    value.iter().zip(&side).map(|(v, s)| v.filter(|_| *s == motor_side).map(|v| v * length)).collect();
                if values.iter().any(Option::is_some) || (!motor_side && !side.contains(&true)) {
                    let name = if motor_side { format!("{} · {}", tr(key), tr("ui-run-motor-side")) } else { tr(key) };
                    row(&mut table, format!("{name} [{length_unit}]"), values);
                }
            }
        }
        Some(table)
    }
}
