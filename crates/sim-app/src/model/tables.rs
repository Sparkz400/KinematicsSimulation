//! The results as tables and plots in the chosen language, for the window to draw as they are.

use super::*;
use crate::numbers;
use sim_components::analysis::{
    MotorLoad, belt_tooth_utilisation, gearbox_gearing_life_h, gearbox_life_h, guide_life_h, guide_life_km,
    motor_bearing_life_h, pulley_bearing_life_h,
};
use sim_components::identify::resonance;
use sim_components::trace::overlay_csv;
use sim_core::TORQUE_PARTS;

/// A table for the window to draw as it is, the header first. Every cell is text in the chosen language.
pub type Table = Vec<Vec<String>>;

/// The label of a quantity of `JointFit`: `ui-trace-` and its name with dashes.
pub(super) fn joint_label(quantity: &str) -> String {
    format!("ui-trace-{}", quantity.replace('_', "-"))
}

/// The four values of `AxisFit`, in its order.
pub(super) const FIT_QUANTITIES: [&str; 4] =
    ["ui-trace-mass", "ui-trace-viscous", "ui-trace-coulomb", "ui-trace-constant"];

/// The overlay of a replayed trace, per quantity of `OVERLAY_KEYS` and per motor: (time, measured) and (time,
/// simulated).
pub type Overlay = Vec<(&'static str, Vec<[Vec<[f64; 2]>; 2]>)>;

/// The overlay of a replayed trace (`Overlay`).
pub(super) fn overlay_of(fit: &TraceFit) -> Overlay {
    let time = &fit.measured.time;
    let line = |values: &[f64]| time.iter().zip(values).map(|(t, v)| [*t, *v]).collect::<Vec<_>>();
    let columns = |m: &sim_components::trace::MotorTrace| [m.torque.clone(), m.speed.clone(), m.following_error()];
    let pairs: Vec<_> =
        fit.measured.motors.iter().zip(&fit.simulated.motors).map(|(m, s)| (columns(m), columns(s))).collect();
    OVERLAY_KEYS
        .iter()
        .enumerate()
        .map(|(q, key)| (*key, pairs.iter().map(|(m, s)| [line(&m[q]), line(&s[q])]).collect()))
        .collect()
}

/// Rows of the sensitivity ranking that are shown: the parameters that matter most.
const TOP_ROWS: usize = 8;

/// A cell for a figure that is not worked out: "–", and after a tab why, which the table shows on hover (`ui::table`).
pub fn off_cell(reason: &str) -> String {
    format!("\u{2013}\t{reason}")
}

/// A number at a readable length, whatever its size: four digits and at most three decimals, so 12.5 reads
/// as 12.50 and 1912.141 as 1912, and 0.0000312 as 3.12e-5; at least three digits, as the exponent has, so 0.0146
/// reads as 0.0146 and not 0.015. Narrow, so that the tables fit the panel.
pub fn short(value: f64) -> String {
    match value.abs() {
        0.0 => "0.000".into(),
        size if (0.01..1e5).contains(&size) => {
            let at = |exponent: i32| format!("{value:.*}", (3 - exponent).clamp(0, 3).max(2 - exponent) as usize);
            let exponent = size.log10().floor() as i32;
            let text = at(exponent);
            // Rounding up into the next power of ten (9.9996) leaves one digit too many.
            let carried = text.parse::<f64>().is_ok_and(|r| r.abs() >= 10f64.powi(exponent + 1));
            if carried { at(exponent + 1) } else { text }
        }
        _ => format!("{value:.2e}"),
    }
}

/// A check's value and limit as `short` writes them; a failing one that would read the same gets as many digits as
/// it takes to tell them apart (1.0004 against 1.000).
pub fn short_pair(value: f64, limit: f64, ok: bool) -> (String, String) {
    let (a, b) = (short(value), short(limit));
    if ok || a != b || value == limit {
        return (a, b);
    }
    let digits = (4..=17).find(|d| format!("{value:.*e}", d - 1) != format!("{limit:.*e}", d - 1)).unwrap_or(17);
    (format!("{value:.*e}", digits - 1), format!("{limit:.*e}", digits - 1))
}

impl Model {
    pub(super) fn header(&self, keys: &[&str]) -> Vec<String> {
        keys.iter().map(|key| self.tr.tr(key).to_string()).collect()
    }

    /// "Figure" and the name of every motor: the header of a table with one row per figure.
    fn per_motor(&self) -> Vec<String> {
        [
            self.header(&["ui-analysis-figure"]),
            self.session.motors.iter().map(|m| self.tr.tr(m.key).to_string()).collect(),
        ]
        .concat()
    }

    fn result(&self, ok: bool) -> String {
        self.tr.tr(if ok { "ui-analysis-ok" } else { "ui-analysis-fail" }).to_string()
    }

    /// A run as tables, each narrow enough for the panel: the figures of the machine, one per row; the load
    /// on the motors, one row per figure and one column per motor; one row per check with its value, its
    /// limit and the result; and where there are error bands, a fourth with the lowest and the highest
    /// value of every check, its worst-case result (also of a check that only a bound brings up) and the
    /// share of the runs it passed, in percent. A figure
    /// the machine does not report is left out. `deviation` is that of a path, which has no cycle time and no dwell.
    fn load_tables(
        &self,
        kind: Analysis,
        load: &CycleLoad,
        verdicts: &[Verdict],
        bands: Option<&[Band]>,
        marks: Option<&CycleMarks>,
        deviation: Option<f64>,
    ) -> Vec<Table> {
        let tr = |key: &str| self.tr.tr(key).to_string();
        let path = deviation.is_some();
        // The lives read the ratings of the parts the config names, as the verdicts do.
        let of = self.computed_for[kind as usize].as_ref();
        let resolved = of.and_then(|of| of.resolved.as_ref());
        let life = resolved.and_then(|cfg| guide_life_km(cfg, load));
        // In the order of `CYCLE_KEYS`; lengths in mm, angles in mrad (where the tool has axes in rad: else all 0).
        let turns = load.path_angle_error_peak > 0.0 || load.dwell_angle_error_peak > 0.0;
        let figures = [
            (!path).then_some(load.duration),
            path.then_some(load.duration),
            deviation.map(|d| d * 1e3),
            Some(load.path_error_peak * 1e3),
            path.then_some(load.tracking_error_peak * 1e3),
            (!path).then_some(load.dwell_error_peak * 1e3),
            turns.then_some(load.path_angle_error_peak * 1e3),
            (turns && path).then_some(load.tracking_angle_error_peak * 1e3),
            (turns && !path).then_some(load.dwell_angle_error_peak * 1e3),
            load.belt_tension.map(|(lowest, _)| lowest),
            load.belt_slack_time,
            load.radial_load_peak,
            load.guide_load.map(|(peak, _)| peak),
            life,
            resolved.and_then(|cfg| guide_life_h(cfg, load)),
        ];
        let mut summary = vec![self.header(&["ui-analysis-figure", "ui-analysis-value"])];
        // Guides the model puts no load across have no load or life worked out: "–" and why, not "0" and "inf".
        let unloaded = !load.guides.is_empty() && load.guide_load.is_none();
        let guides = ["ui-analysis-guide-load", "ui-analysis-guide-life", "ui-analysis-guide-life-h"];
        let cap = sim_components::marks::LIFE_CAP_H;
        summary.extend(CYCLE_KEYS.iter().zip(figures).filter_map(|(key, value)| {
            let cell = match value {
                Some(hours) if *key == "ui-analysis-guide-life-h" && hours > cap => format!("> {cap:e}"),
                Some(value) => short(value),
                None if unloaded && guides.contains(key) => off_cell(&tr("not-judged-no-guide-load")),
                None => return None,
            };
            Some(vec![tr(key), cell])
        }));
        // In the order of `MOTOR_KEYS`.
        let values = |m: &MotorLoad| {
            [
                m.peak_torque,
                m.rms_torque,
                m.cubic_mean_torque,
                m.winding_rise,
                m.energy_in,
                m.energy_regenerated,
                m.resistor_energy,
                m.resistor_energy / load.duration,
                m.peak_dc_link_voltage,
                m.mains_energy,
                m.housing_rise,
                m.drive_overload,
            ]
        };
        // A figure whose effect is off reads 0 without being worked out: "–", the switch it needs on hover (`OFF_CELL`).
        let cfg = of.map_or(&*self.config, |of| &of.config);
        let on = |effect: &str| cfg.bool(&format!("effects.{effect}")).unwrap_or(false);
        let needs = |effects: &[&str]| {
            effects
                .iter()
                .find(|e| !on(e))
                .map(|e| off_cell(&self.tr.tr_arg("ui-analysis-effect-off", tr(&format!("effect-{e}")).as_str())))
        };
        // In the order of `MOTOR_KEYS`: the switches each figure needs.
        let switches: [&[&str]; 12] = [
            &[],
            &[],
            &[],
            &[],
            &[],
            &[],
            &["dc_link"],
            &["dc_link"],
            &["dc_link"],
            &["dc_link", "regenerative_supply"],
            &["motor_thermal_nodes"],
            &["drive_overload"],
        ];
        let mut motors = vec![self.per_motor()];
        for (i, key) in MOTOR_KEYS.iter().enumerate() {
            let cell = |m: &MotorLoad| needs(switches[i]).unwrap_or_else(|| short(values(m)[i]));
            motors.push([vec![tr(key)], load.motors.iter().map(cell).collect()].concat());
        }
        // In the order of `LIFE_KEYS`; a row only where some motor has the figure.
        let lives = |m: &MotorLoad| -> [Option<f64>; 5] {
            let Some(cfg) = resolved else { return [None; 5] };
            [
                pulley_bearing_life_h(cfg, m),
                gearbox_life_h(cfg, m),
                gearbox_gearing_life_h(cfg, m),
                motor_bearing_life_h(cfg, m),
                belt_tooth_utilisation(cfg, m).ok().flatten(),
            ]
        };
        for (i, key) in LIFE_KEYS.iter().enumerate() {
            let row: Vec<Option<f64>> = load.motors.iter().map(|m| lives(m)[i]).collect();
            if row.iter().any(Option::is_some) {
                let missing = || off_cell(&tr("ui-analysis-no-rating"));
                motors.push([vec![tr(key)], row.into_iter().map(|v| v.map_or_else(missing, short)).collect()].concat());
            }
        }
        let motor = |k: usize| tr(self.session.motors[k].key);
        let named = |v: &Verdict| vec![tr(&self.check_key(v.check, v.motor)), v.motor.map_or(String::new(), motor)];
        let mut checks = vec![self.header(&VERDICT_KEYS)];
        checks.extend(verdicts.iter().enumerate().map(|(i, v)| {
            let (mut value, limit) = short_pair(v.value, v.limit, v.ok);
            if sim_components::marks::life_above_cap(v) {
                value = format!("> {:e}", sim_components::marks::LIFE_CAP_H);
            }
            let notes = marks.and_then(|m| m.notes.get(i)).map_or(&[][..], Vec::as_slice);
            let within = notes.contains(&sim_components::marks::Note::FailsWithinBounds);
            let undecided = v.ok && notes.contains(&sim_components::marks::Note::WithinNumericalError);
            let result = if within {
                tr("ui-analysis-ok-fails-within-bounds")
            } else if undecided {
                tr("report-undecided")
            } else {
                self.result(v.ok)
            };
            let source = marks.and_then(|m| m.sources.get(i)).map_or(String::new(), |s| tr(&s.key()));
            let notes = notes.iter().map(|n| n.text(&self.tr)).collect::<Vec<_>>().join("; ");
            [named(v), vec![value, limit, result, source, notes]].concat()
        }));
        // The checks the config asks for that were not judged: no value, no limit, and why.
        for n in marks.map_or(&[][..], |m| m.not_judged.as_slice()) {
            let row = [tr(&self.check_key(n.check, n.motor)), n.motor.map_or(String::new(), motor)];
            checks.push(
                [row.to_vec(), vec![String::new(), String::new(), n.text(&self.tr), String::new(), String::new()]]
                    .concat(),
            );
        }
        for (i, line) in marks.map_or(&[][..], |m| m.left_out.as_slice()).iter().enumerate() {
            summary.push(vec![if i == 0 { tr("left-out-title") } else { String::new() }, line.clone()]);
        }
        let mut tables = vec![summary, motors, checks];
        if let Some(bands) = bands {
            let mut banded = vec![self.header(&BAND_KEYS)];
            banded.extend(bands.iter().map(|b| {
                // A limit with bounds of its own shows its range: the worst case may fail on it.
                let limit = if b.limit_low == b.limit_high {
                    short(b.limit_low)
                } else {
                    format!("{} … {}", short(b.limit_low), short(b.limit_high))
                };
                [
                    named(&b.verdict),
                    vec![short(b.low), short(b.high), self.result(b.ok), short(100.0 * b.share_shown(4)), limit],
                ]
                .concat()
            }));
            tables.push(banded);
        }
        tables
    }

    /// The analysed cycle as the tables of `load_tables`. Empty until a cycle was analysed.
    pub fn cycle_tables(&self) -> Vec<Table> {
        let Some((load, verdicts, _)) = &self.cycle_report else { return Vec::new() };
        self.load_tables(Analysis::Cycle, load, verdicts, self.bands.as_deref(), self.cycle_marks.as_ref(), None)
    }

    /// How far the numerics may have every figure and check of the analysed cycle wrong, where that was asked for: its
    /// value, the error in the same unit and the order it closed in with.
    pub fn numerics_table(&self) -> Option<Table> {
        let study = self.cycle_marks.as_ref()?.numerics.as_ref()?;
        let tr = |key: &str| self.tr.tr(key).to_string();
        let linear = |k: Option<usize>| k.is_some_and(|k| self.session.motor_linear.get(k).copied().unwrap_or(false));
        let motor = |k: Option<usize>| k.map_or(String::new(), |k| tr(self.session.motors[k].key));
        let row = |name: String, k: Option<usize>, value: f64, n: &sim_components::numerics::Numerical| {
            let order = n.order.map_or("–".into(), |p| format!("{p:.1}"));
            vec![
                name,
                motor(k),
                short(value),
                format!("± {:.1e}", n.error),
                order,
                tr(&format!("resolution-{}", n.method())),
            ]
        };
        let figures = study
            .figures
            .iter()
            .map(|f| row(format!("{} [{}]", tr(&f.key()), f.unit(linear(f.motor))), f.motor, f.value, &f.numerical));
        let checks = study.checks.iter().map(|(v, n)| row(tr(&self.check_key(v.check, v.motor)), v.motor, v.value, n));
        Some([self.header(&NUMERICS_KEYS)].into_iter().chain(figures).chain(checks).collect())
    }

    /// The worst corners of the bounds, where the cycle was analysed with that search: per check and motor the worst
    /// value found, its limit there and the result, and which bounded values are at their high and which at their
    /// low bound (their config paths, separated by commas).
    pub fn worst_table(&self) -> Option<Table> {
        let (worst, paths) = self.worst.as_ref()?;
        let tr = |key: &str| self.tr.tr(key).to_string();
        let mut rows = vec![self.header(&WORST_KEYS)];
        for w in worst {
            let v = &w.verdict;
            let at = |high: bool| {
                paths
                    .iter()
                    .zip(&w.high)
                    .filter(|(_, h)| **h == Some(high))
                    .map(|(path, _)| path.as_str())
                    .collect::<Vec<_>>()
                    .join(", ")
            };
            let motor = v.motor.map_or(String::new(), |k| tr(self.session.motors[k].key));
            let (value, limit) = short_pair(v.value, v.limit, v.ok);
            rows.push(vec![
                tr(&self.check_key(v.check, v.motor)),
                motor,
                value,
                limit,
                self.result(v.ok),
                at(true),
                at(false),
            ]);
        }
        Some(rows)
    }

    /// The label key of a check (`report::check_key`): the motor's kind decides its unit; without a motor the first one's.
    pub fn check_key(&self, check: &str, motor: Option<usize>) -> String {
        let linear = self.session.motor_linear.get(motor.unwrap_or(0)).copied().unwrap_or(false);
        sim_components::report::check_key(check, linear)
    }

    /// The motors of the search as ranked: passing ones first, cheapest first. Per motor its gearbox and axis (empty:
    /// the config's own), the mass of motor and gearbox, the installed mass that stands in for the price
    /// (`Candidate::cost`), result, and the check nearest to its limit with value over limit, or why the cycle was
    /// not run. An axis ruled out by its catalogue numbers has a row without motor. No more columns than the panel is
    /// wide: the cycle analysis has the rest.
    pub fn search_table(&self) -> Option<Table> {
        let (found, _) = self.candidates.as_ref()?;
        let tr = |key: &str| self.tr.tr(key).to_string();
        let mut table = vec![self.header(&SEARCH_KEYS)];
        for c in found {
            let reason = format!("ui-search-{}", c.refused);
            let (check, share) = match (c.tightest(), &c.result) {
                (Some((check, share)), _) => (tr(&self.check_key(check, None)), short(share)),
                (None, Some(_)) => (String::new(), String::new()),
                (None, None) => (tr(if self.tr.has(&reason) { &reason } else { "ui-search-refused" }), String::new()),
            };
            let mass = |kg: f64| if kg.is_finite() { short(kg) } else { String::new() };
            table.push(vec![
                c.article.to_string(),
                c.gearbox.clone(),
                c.axis.clone(),
                mass(c.mass),
                mass(c.cost),
                match c.figures.as_ref().and_then(|f| f.unslowed_s.map(|full| (f.cycle_s, full))) {
                    Some((time, full)) => {
                        let times = format!("{} / {}", short(time), short(full));
                        format!("{}, {}", self.result(c.passes()), self.tr.tr_arg("ui-search-slowed", &times))
                    }
                    None => self.result(c.passes()),
                },
                check,
                share,
                // What the row's figures rest on that the catalogue does not print (`Figures::estimated`).
                c.figures
                    .iter()
                    .flat_map(|f| &f.estimated)
                    .map(|e| tr(&format!("estimate-{e}")))
                    .collect::<Vec<_>>()
                    .join(", "),
            ]);
        }
        Some(table)
    }

    /// The path that was run as the three tables of `load_tables`. Empty until a path was run.
    pub fn path_tables(&self) -> Vec<Table> {
        let Some(run) = &self.path_run else { return Vec::new() };
        self.load_tables(Analysis::Path, &run.load, &run.verdicts, None, None, Some(run.deviation))
    }

    /// The planned path for a plot, with the labels of its two directions: the second axis over the first,
    /// or on a machine with one axis its position over the time.
    pub fn path_plot(&self) -> Option<(String, String, Vec<[f64; 2]>)> {
        let run = self.path_run.as_ref()?;
        let axis = |i: usize| format!("{} [{}]", self.tr.tr(self.session.axes[i].key), self.session.axes[i].unit);
        Some(match self.session.axes.len() {
            1 => (
                self.tr.tr("ui-time").to_string(),
                axis(0),
                run.points.iter().map(|(time, pose)| [*time, pose[0]]).collect(),
            ),
            _ => (axis(0), axis(1), run.points.iter().map(|(_, pose)| [pose[0], pose[1]]).collect()),
        })
    }

    /// The replayed trace as two tables: per motor how far the simulation is from the trace (torque and
    /// following error, RMS and peak of the difference), and per axis and fitted value what the config has,
    /// what the trace says and the standard error of that. Empty until a trace was replayed.
    pub fn trace_tables(&self) -> Vec<Table> {
        let Some(fit) = &self.trace_fit else { return Vec::new() };
        let tr = |key: &str| self.tr.tr(key).to_string();
        let mut replayed = vec![self.per_motor()];
        for (i, key) in TRACE_KEYS.iter().enumerate() {
            replayed.push([vec![tr(key)], fit.differences.iter().map(|d| short(d[i])).collect()].concat());
        }
        let mut fitted = vec![self.header(&FIT_KEYS)];
        for (axis, fit) in self.session.axes.iter().zip(&fit.fits) {
            let Some(fit) = fit else { continue };
            let (values, details) = if axis.unit == "rad" {
                (FIT_QUANTITIES_TURNING, FIT_DETAIL_KEYS_TURNING)
            } else {
                (FIT_QUANTITIES, FIT_DETAIL_KEYS)
            };
            for (q, key) in values.iter().enumerate() {
                fitted.push(vec![
                    format!("{} · {}", tr(axis.key), tr(key)),
                    short(fit.config[q]),
                    short(fit.fitted[q]),
                    short(fit.error[q]),
                ]);
            }
            // The friction beyond its sliding level, where the trace tells it (`identify::friction_details`).
            for d in &fit.details {
                let q = sim_components::identify::FRICTION_DETAILS.iter().position(|q| *q == d.quantity);
                fitted.push(vec![
                    format!("{} · {}", tr(axis.key), q.map_or(String::new(), |q| tr(details[q]))),
                    short(d.config),
                    short(d.fitted),
                    short(d.error),
                ]);
            }
        }
        // In the motors' coordinates: the payload's factor (or its step), then per motor, then per link by its name.
        for v in fit.joints.iter().flatten().flat_map(|j| &j.values) {
            let of = match self.session.motors.iter().find(|m| m.id == v.of) {
                Some(m) => tr(m.key),
                None if v.of == "payload" => tr("ui-trace-payload"),
                None => v.of.clone(),
            };
            fitted.push(vec![
                format!("{of} · {}", tr(&joint_label(v.quantity))),
                short(v.config),
                short(v.fitted),
                short(v.error),
            ]);
        }
        for (time, error) in fit.joints.iter().flatten().flat_map(|j| j.payload_steps.iter().copied()) {
            fitted.push(vec![tr("ui-trace-payload-step"), String::new(), short(time), short(error)]);
        }
        if let Some(Ok(s)) = &fit.stiffness {
            fitted.push(vec![tr("ui-trace-stiffness-factor"), short(1.0), short(s.factor), short(s.error)]);
        }
        let mut identified = vec![self.header(&IDENTIFY_KEYS)];
        for (motor, found) in self.session.motors.iter().zip(&fit.identified) {
            let named = |name: &str| (tr(motor.key), tr(&format!("identify-{name}")));
            for (name, e) in found.estimates() {
                let (low, high) = e.interval();
                let (motor, quantity) = named(name);
                identified.push(vec![
                    motor,
                    quantity,
                    short(e.value),
                    short(e.error),
                    format!("{} … {}", short(low), short(high)),
                ]);
            }
            for (name, value) in found.qualities() {
                let (motor, quantity) = named(name);
                identified.push(vec![motor, quantity, short(value), String::new(), String::new()]);
            }
        }
        vec![replayed, fitted, identified]
    }

    /// What the fit says to change in the config, one line per value, and which axis it could not fit.
    pub fn trace_advice(&self) -> Vec<String> {
        let Some(fit) = &self.trace_fit else { return Vec::new() };
        let mut lines: Vec<(&str, String)> = self
            .session
            .axes
            .iter()
            .zip(&fit.fits)
            .flat_map(|(axis, fit)| match fit {
                Some(fit) => fit.advice(axis.id).to_vec(),
                None => vec![("fit-axis-skipped", axis.id.to_string())],
            })
            .collect();
        match &fit.joints {
            Some(Some(joints)) => lines.extend(joints.advice()),
            Some(None) => lines.push(("fit-joints-skipped", String::new())),
            None => {}
        }
        match &fit.stiffness {
            Some(Ok(s)) => lines.push(s.advice()),
            Some(Err(e)) => lines.push((e.key, e.detail.clone())),
            None => {}
        }
        lines.into_iter().map(|(key, detail)| self.tr.tr_arg(key, &detail)).collect()
    }

    /// Measured against simulated, per quantity of `OVERLAY_KEYS` (torque, speed, following error at the motor)
    /// and per motor: (time, measured value) and (time, simulated value). Empty until a trace was replayed.
    /// Worked out once, when the trace arrives: a frame used to copy the whole trace for it.
    pub fn overlay(&self) -> &Overlay {
        &self.overlay
    }

    /// Writes the overlay as `sim-cli replay --out` does, in the background; the message comes with `poll`.
    pub fn export_overlay(&mut self, path: &std::path::Path) {
        let Some(fit) = &self.trace_fit else { return };
        let ids: Vec<&str> = self.session.motors.iter().map(|m| m.id).collect();
        let text = numbers::csv(overlay_csv(&ids, &fit.measured, &fit.simulated), self.units.comma);
        let path = path.to_path_buf();
        self.write_in_background(move || match sim_core::files::write_atomic(&path, text) {
            Ok(()) => Ok(("ui-overlay-exported", path.display().to_string())),
            Err(e) => Err(("ui-export-failed", format!("{}: {e}", path.display()))),
        });
    }

    /// The operating points of the analysed cycle, as `sim-cli analyze --points` writes them, motor after motor:
    /// how many there are, and the header with the rows in `rows`. `None` until a cycle was analysed.
    pub fn points_table(&self, rows: std::ops::Range<usize>) -> Option<(usize, Table)> {
        let (load, _, _) = self.cycle_report.as_ref()?;
        // A motor of the other kind than the header's gets its own units in its name cell.
        let header_linear = self.motors_linear();
        let all = self
            .session
            .motors
            .iter()
            .zip(&load.motors)
            .enumerate()
            .flat_map(|(k, (motor, m))| m.points.iter().map(move |p| (k, motor, p)));
        let shown = all.clone().skip(rows.start).take(rows.len()).map(|(k, motor, (speed, torque))| {
            let mut name = self.tr.tr(motor.key).to_string();
            if self.motor_is_linear(k) != header_linear {
                name = format!("{name} [{}; {}]", self.motor_speed_label(k), self.motor_torque_label(k));
            }
            vec![name, short(*speed * self.motor_speed_scale(k)), short(*torque)]
        });
        let mut header = self.header(&POINTS_KEYS);
        (header[1], header[2]) = (self.speed_label(), self.torque_label());
        Some((all.count(), [vec![header], shown.collect()].concat()))
    }

    /// The label of the motor speed's axis in the unit chosen; m/s where every motor is linear.
    pub fn speed_label(&self) -> String {
        self.speed_label_of(self.motors_linear())
    }

    /// The label of the motor torque's axis: a force in N where every motor is linear.
    pub fn torque_label(&self) -> String {
        self.torque_label_of(self.motors_linear())
    }

    /// The speed axis label of a linear (m/s) or a rotary (rad/s or rpm) motor.
    fn speed_label_of(&self, linear: bool) -> String {
        let key = match () {
            _ if linear => "ui-points-speed-linear",
            _ if self.units.rpm => "ui-points-speed-rpm",
            _ => "ui-points-speed",
        };
        self.tr.tr(key).to_string()
    }

    fn torque_label_of(&self, linear: bool) -> String {
        self.tr.tr(if linear { "ui-points-torque-linear" } else { "ui-points-torque" }).to_string()
    }

    /// Whether motor `k` is linear (`Machine::motor_linear`).
    pub fn motor_is_linear(&self, k: usize) -> bool {
        self.session.motor_linear.get(k).copied().unwrap_or(false)
    }

    /// The speed axis label of motor `k`'s chart: a machine with rotary and linear motors has each on its own unit.
    pub fn motor_speed_label(&self, k: usize) -> String {
        self.speed_label_of(self.motor_is_linear(k))
    }

    /// The torque axis label of motor `k`'s chart.
    pub fn motor_torque_label(&self, k: usize) -> String {
        self.torque_label_of(self.motor_is_linear(k))
    }

    /// Whether every motor of the machine is linear (`Machine::motor_linear`): speeds in m/s, forces in N.
    pub fn motors_linear(&self) -> bool {
        !self.session.motor_linear.is_empty() && self.session.motor_linear.iter().all(|l| *l)
    }

    /// The factor of motor `k`'s speeds: 1 for a linear motor (m/s), else the unit chosen.
    pub fn motor_speed_scale(&self, k: usize) -> f64 {
        if self.motor_is_linear(k) { 1.0 } else { self.units.scale("rad/s").0 }
    }

    /// The operating points per motor as (speed, torque), and the torque-speed curves (`Curves`): of the analysed
    /// cycle (`Analysis::Cycle`) or of the path that was run (`Analysis::Path`). `None` until there is one.
    pub fn points_plot(&self, kind: Analysis) -> Option<(Vec<Vec<[f64; 2]>>, Curves)> {
        let (load, curves) = match kind {
            Analysis::Path => self.path_run.as_ref().map(|run| (&run.load, &run.curves))?,
            _ => self.cycle_report.as_ref().map(|(load, _, curves)| (load, curves))?,
        };
        // Speeds in the unit chosen (`units`).
        let points = load
            .motors
            .iter()
            .enumerate()
            .map(|(k, m)| {
                let rpm = self.motor_speed_scale(k);
                m.points.iter().map(|(speed, torque)| [*speed * rpm, *torque]).collect()
            })
            .collect();
        let curves = curves
            .iter()
            .enumerate()
            .map(|(k, chart)| crate::runs::scaled_speeds(chart, self.motor_speed_scale(k)))
            .collect();
        Some((points, curves))
    }

    /// The parts of each motor's torque over the scopes' time window: per motor its name with the unit, and per
    /// part of `TORQUE_PARTS` and then the torque itself the label and the points (time, torque). Empty for a machine
    /// that does not report the parts.
    pub fn breakdown_lines(&self) -> Vec<(String, Vec<(String, Vec<[f64; 2]>)>)> {
        let signals = &self.session.signals;
        let lines = |motor: &sim_core::MotorInfo| -> Option<(String, Vec<(String, Vec<[f64; 2]>)>)> {
            let ids = TORQUE_PARTS
                .iter()
                .map(|part| format!("motor.{}.torque_{part}", motor.id))
                .chain([format!("motor.{}.torque", motor.id)]);
            let places: Vec<usize> = ids.map(|id| signals.iter().position(|s| s.id == id)).collect::<Option<_>>()?;
            let title = format!("{} [{}]", self.tr.tr(motor.key), signals[places[4]].unit);
            Some((
                title,
                places
                    .iter()
                    .zip(BREAKDOWN_KEYS)
                    .map(|(&i, key)| (self.tr.tr(key).to_string(), self.trace(i).points.clone()))
                    .collect(),
            ))
        };
        self.session.motors.iter().filter_map(lines).collect()
    }

    /// The parts of each motor's torque over the analysed cycle: one row per part and one for the torque itself, per
    /// motor its peak and its RMS in N m. `None` until a cycle was analysed, and for a machine that does not report the
    /// parts.
    pub fn breakdown_table(&self) -> Option<Table> {
        let (load, _, _) = self.cycle_report.as_ref()?;
        let parts: Vec<[(f64, f64); 4]> = load.motors.iter().map(|m| m.torque_parts).collect::<Option<_>>()?;
        let tr = |key: &str| self.tr.tr(key).to_string();
        let mut header = vec![tr("ui-effects-part")];
        for motor in &self.session.motors {
            header.extend(["ui-effects-peak", "ui-effects-rms"].map(|key| format!("{} · {}", tr(motor.key), tr(key))));
        }
        let mut table = vec![header];
        for (i, key) in BREAKDOWN_KEYS.iter().enumerate() {
            let cells = load.motors.iter().zip(&parts).flat_map(|(m, p)| {
                let (peak, rms) = p.get(i).copied().unwrap_or((m.peak_torque, m.rms_torque));
                [short(peak), short(rms)]
            });
            table.push([vec![tr(key)], cells.collect()].concat());
        }
        Some(table)
    }

    /// Where the energy drawn from the supply over the analysed cycle went: the supply, every row of the budget that
    /// is not exactly zero (an effect that is off), and what is not accounted for; in J and in percent of the supply.
    /// `None` until a cycle was analysed, and for a machine that does not report its losses.
    pub fn budget_table(&self) -> Option<Table> {
        let budget = self.cycle_report.as_ref()?.0.budget.as_ref()?;
        let tr = |key: &str| self.tr.tr(key).to_string();
        let line = |label: String, energy: f64| {
            let percent = if budget.supply > 0.0 { short(100.0 * energy / budget.supply) } else { "–".to_string() };
            vec![label, short(energy), percent]
        };
        let mut table = vec![
            self.header(&["ui-effects-item", "ui-effects-energy", "ui-effects-share"]),
            line(tr("budget-supply"), budget.supply),
        ];
        table.extend(
            budget
                .rows
                .iter()
                .filter(|r| r.energy != 0.0)
                .map(|r| line(format!("{} · {}", tr(&r.owner_key), tr(&r.quantity_key)), r.energy)),
        );
        table.push(line(tr("budget-unaccounted"), budget.unaccounted()));
        Some(table)
    }

    /// The energy budget of the analysed cycle as a flow diagram, in three columns of (label, energy in J), every
    /// energy above zero. The first holds the supply and every store that gave energy back over the cycle (a row of the
    /// budget below zero); the second what the electrical side lost or stored (the rows `EnergyBudget::
    /// electrical_unaccounted` counts, and what that leaves), and last the shaft work, with what the machine's stores
    /// gave back; the third what the machine lost or stored, and what its own balance leaves. So the first column adds
    /// up to the second, the second's last to the third, and the second and third less what the first has beyond the
    /// supply are the supply, as the budget's rows and what it leaves unaccounted are. Rows that are exactly zero (an
    /// effect that is off) are left out, as in `budget_table`. `None` where that has nothing.
    pub fn budget_flows(&self) -> Option<[Vec<(String, f64)>; 3]> {
        let budget = self.cycle_report.as_ref()?.0.budget.as_ref()?;
        let tr = |key: &str| self.tr.tr(key).to_string();
        let electrical = |id: &str| {
            id.starts_with("copper.")
                || id.starts_with("emf.")
                || matches!(id, "resistor" | "discharge" | "mains" | "line_module" | "windings" | "capacitors")
        };
        let unaccounted = |energy: f64| (tr("budget-unaccounted"), energy);
        let stage = |side: bool, rest: f64| -> Vec<(String, f64)> {
            let rows = budget.rows.iter().filter(|r| r.energy != 0.0 && electrical(&r.id) == side);
            rows.map(|r| (format!("{} · {}", tr(&r.owner_key), tr(&r.quantity_key)), r.energy))
                .chain([unaccounted(rest)])
                .collect()
        };
        let electrical_rest = budget.electrical_unaccounted();
        let (supplied, machine) = (stage(true, electrical_rest), stage(false, budget.unaccounted() - electrical_rest));
        let given_back = |items: &[(String, f64)]| {
            items.iter().filter(|(_, e)| *e < 0.0).map(|(label, e)| (label.clone(), -e)).collect::<Vec<_>>()
        };
        let taken = |items: &[(String, f64)]| items.iter().filter(|(_, e)| *e > 0.0).cloned().collect::<Vec<_>>();
        let back: f64 = given_back(&machine).iter().map(|(_, e)| e).sum();
        // Grid export belongs on the sink side. A negative source bar
        // reverses the stacking and falsely hides returning storage.
        let mut first = Vec::new();
        let mut second = taken(&supplied);
        if budget.supply > 0.0 {
            first.push((tr("budget-supply"), budget.supply));
        }
        if budget.supply < 0.0 {
            second.push((tr("ui-effects-feed-back"), -budget.supply));
        }
        first.extend(given_back(&supplied));
        first.extend(given_back(&machine));
        second.push((tr("ui-effects-shaft-work"), (budget.shaft_work + back).max(0.0)));
        Some([first, second, taken(&machine)])
    }

    /// Per motor whose response left frequencies out, a line naming them (`sweep-left-out`).
    pub fn sweep_notes(&self) -> Vec<String> {
        let motors = self.session.motors.iter();
        motors
            .zip(&self.sweep_left_out)
            .filter_map(|(motor, hz)| {
                hz.as_ref().map(|hz| self.tr.tr_arg("sweep-left-out", &format!("{}: {hz}", self.tr.tr(motor.key))))
            })
            .collect()
    }

    /// One row per figure, one column per motor: the resonance of the load on the belt in each frequency
    /// response (`identify::resonance`), and its damping ratio. Empty where a response has no dip with both
    /// flanks. `None` until a sweep was run.
    pub fn sweep_table(&self) -> Option<Table> {
        let sweeps = self.sweeps.as_ref()?;
        let found: Vec<_> = sweeps.iter().map(|points| resonance(points)).collect();
        let cells = |value: fn(&sim_components::identify::Resonance) -> f64| {
            found.iter().map(move |r| r.as_ref().map_or(String::new(), |r| short(value(r))))
        };
        let rows = [
            (SWEEP_KEYS[0], cells(|r| r.frequency).collect::<Vec<_>>()),
            (SWEEP_KEYS[1], cells(|r| r.damping).collect()),
        ];
        Some(
            [
                vec![self.per_motor()],
                rows.into_iter().map(|(key, cells)| [vec![self.tr.tr(key).to_string()], cells].concat()).collect(),
            ]
            .concat(),
        )
    }

    /// The fit of a measured frequency response, as `sim-cli fit --sweep` writes it: resonance and damping of
    /// the config's own response and of the measured one, and the standard error of the frequency.
    pub fn sweep_fit_table(&self) -> Option<Table> {
        let (motor, fit) = self.sweep_fit.as_ref()?;
        let name = |key: &str| format!("{} · {}", self.tr.tr(self.session.motors[*motor].key), self.tr.tr(key));
        Some(vec![
            self.header(&FIT_KEYS),
            vec![
                name(SWEEP_KEYS[0]),
                short(fit.config.frequency),
                short(fit.fitted.frequency),
                short(fit.fitted.frequency_error),
            ],
            vec![name(SWEEP_KEYS[1]), short(fit.config.damping), short(fit.fitted.damping), String::new()],
        ])
    }

    /// What the fit of a measured frequency response says to change in the config.
    pub fn sweep_fit_advice(&self) -> Option<String> {
        let (key, detail) = self.sweep_fit.as_ref()?.1.advice();
        Some(self.tr.tr_arg(key, &detail))
    }

    /// The parameters the cycle depends on most, strongest first: the low and high value each was run
    /// with, and what that did to peak torque, RMS torque and cycle time, in percent.
    pub fn sensitivity_table(&self) -> Option<Table> {
        let (nominal, rows) = self.sensitivity.as_ref()?;
        let mut table = vec![self.header(&SENSITIVITY_KEYS)];
        for row in rows.iter().take(TOP_ROWS) {
            let c = row.changes(nominal).map(|change| change * 100.0);
            let pair = |low: f64, high: f64| format!("{low:+.1} / {high:+.1}");
            table.push(vec![
                self.param_label(&row.path),
                short(row.bounds.0),
                short(row.bounds.1),
                pair(c[0], c[1]),
                pair(c[2], c[3]),
                pair(c[4], c[5]),
            ]);
        }
        Some(table)
    }

    /// The optimiser's result: cycle time and settling before and after, and every setting it would change.
    pub fn optimised_table(&self) -> Option<Table> {
        let found = self.optimised.as_ref()?;
        let mut table = vec![self.header(&OPTIMISED_KEYS)];
        table.push(vec![
            self.tr.tr("ui-analysis-cycle-time").to_string(),
            short(found.before.duration),
            short(found.after.duration),
        ]);
        table.push(vec![
            self.tr.tr("ui-analysis-dwell-error").to_string(),
            short(found.before.dwell_error_peak * 1e3),
            short(found.after.dwell_error_peak * 1e3),
        ]);
        if found.before.dwell_angle_error_peak > 0.0 {
            table.push(vec![
                self.tr.tr("ui-analysis-dwell-angle-error").to_string(),
                short(found.before.dwell_angle_error_peak * 1e3),
                short(found.after.dwell_angle_error_peak * 1e3),
            ]);
        }
        // The new cycle itself is applied whole; its lifts say what changed in it (segments counted from 1).
        for (path, before, after) in found.changes.iter().filter(|c| c.0 != "cycle.segment") {
            table.push(vec![self.param_label(path), before.clone(), after.clone()]);
        }
        // A move given a way round the obstacles: its via points, the lines through them rounded within the corner tolerance.
        for route in &found.routes {
            table.push(vec![
                self.tr.tr_arg("optimised-route", &(route.segment + 1).to_string()),
                String::new(),
                route
                    .via
                    .iter()
                    .map(|point| point.iter().map(|x| short(*x)).collect::<Vec<_>>().join(", "))
                    .collect::<Vec<_>>()
                    .join("; "),
            ]);
        }
        for lift in &found.lifts {
            let segments = lift.segments.map(|i| (i + 1).to_string()).join(", ");
            table.push(vec![self.tr.tr_arg("optimised-lift", &segments), short(lift.before), short(lift.after)]);
            if let Some(via) = &lift.via {
                table.push(vec![
                    self.tr.tr_arg("optimised-via", &segments),
                    String::new(),
                    via.iter()
                        .map(|point| point.iter().map(|x| short(*x)).collect::<Vec<_>>().join(", "))
                        .collect::<Vec<_>>()
                        .join("; "),
                ]);
            }
        }
        // Judged in the error bands: the fastest setting on the config as written, what it fails there, and what the
        // cycle as configured fails there already (not judged).
        if let Some(robust) = &found.robust {
            let checks = |checks: &[&str]| {
                checks.iter().map(|c| self.tr.tr(&self.check_key(c, None)).to_string()).collect::<Vec<_>>().join(", ")
            };
            table.push(vec![
                self.tr.tr("optimised-fastest").to_string(),
                String::new(),
                short(robust.nominal_duration),
            ]);
            table.push(vec![
                self.tr
                    .tr(if robust.worst { "optimised-fastest-fails-worst" } else { "optimised-fastest-fails" })
                    .to_string(),
                String::new(),
                checks(&robust.nominal_fails),
            ]);
            let excused = if robust.worst { "optimised-excused-worst" } else { "optimised-excused" };
            table.push(vec![self.tr.tr(excused).to_string(), String::new(), checks(&robust.excused)]);
        }
        Some(table)
    }

    /// The optimiser's front of energy against cycle time (`Optimised::front`): (cycle time, energy per cycle) of each
    /// point, and the result's cycle time.
    pub fn optimised_front(&self) -> Option<(Vec<[f64; 2]>, f64)> {
        let found = self.optimised.as_ref().filter(|found| !found.front.is_empty())?;
        Some((found.front.iter().map(|p| [p.duration, p.energy]).collect(), found.after.duration))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 9.9996 rounds up to 10.00 (four digits), not 10.000; a failing 1.0004 against 1.000 shows the difference
    /// (1.0004e0 against 1.0000e0), a passing one does not; only plain SI units take a prefix.
    #[test]
    fn numbers_keep_four_digits_and_failing_checks_show_their_difference() {
        assert_eq!(short(9.9996), "10.00");
        assert_eq!(short(1.0004), "1.000");
        assert_eq!(short_pair(1.0004, 1.0, false), ("1.0004e0".to_string(), "1.0000e0".to_string()));
        assert_eq!(short_pair(1.0004, 1.0, true), ("1.000".to_string(), "1.000".to_string()));
        assert_eq!(display_scale(0.05, "%"), (1.0, ""));
        assert_eq!(display_scale(0.05, "1/h"), (1.0, ""));
        assert_eq!(display_scale(0.05, "m"), (1e3, "m"));
    }

    #[test]
    fn a_figure_whose_effect_is_off_reads_a_dash_with_the_reason() {
        let mut model = Model::new(MACHINES[0], "en");
        let motors = model.session.motors.iter().map(|m| MotorLoad { id: m.id.into(), ..MotorLoad::default() });
        let load = CycleLoad { duration: 1.0, motors: motors.collect(), ..CycleLoad::default() };
        model.cycle_report = Some((load, Vec::new(), Vec::new()));
        let housing = |model: &Model| {
            let label = model.tr.tr("ui-analysis-housing-rise").to_string();
            model.cycle_tables()[1].iter().find(|row| row[0] == label).expect("housing row")[1].clone()
        };
        model.config.set_text("effects.motor_thermal_nodes = false").unwrap();
        let off = housing(&model);
        assert!(off.starts_with("\u{2013}\t") && off.contains(model.tr.tr("effect-motor_thermal_nodes")), "{off}");
        model.config.set_text("effects.motor_thermal_nodes = true").unwrap();
        assert_eq!(housing(&model), "0.000");
    }
}
