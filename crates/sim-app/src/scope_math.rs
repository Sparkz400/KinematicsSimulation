//! What the scopes show beside the signals: the user's formulas over them, and what each line does between two cursors.
//! Worked out in the background from the whole samples; the window shows what came last.

use crate::formula::Formula;
use crate::model::{Job, Model, answer};
use crate::runs::{History, Thinned, Trace};
use sim_core::SignalInfo;
use std::sync::Arc;
use std::time::{Duration, Instant};

/// A line of the scopes: a signal or one of the formulas, by its place.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum LineOf {
    Signal(usize),
    Formula(usize),
}

/// What a line does at the cursors and between them, its samples joined by straight lines.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Measure {
    pub at: [f64; 2],
    /// From the first cursor to the second, per second; `None` for both at one time.
    pub slope: Option<f64>,
    pub min: f64,
    pub max: f64,
    pub mean: f64,
    pub rms: f64,
    pub integral: f64,
}

impl Measure {
    /// Of the samples (time, value) in order of time; `None` where a cursor is not among them.
    pub fn of(samples: impl Iterator<Item = [f64; 2]>, cursors: [f64; 2]) -> Option<Self> {
        let [from, to] = [cursors[0].min(cursors[1]), cursors[0].max(cursors[1])];
        // The samples between the cursors, with the values where these cut the lines.
        let mut between: Vec<[f64; 2]> = Vec::new();
        let mut before: Option<[f64; 2]> = None;
        let mut whole = false;
        for sample in samples.filter(|s| s[1].is_finite()) {
            let cut = |time: f64| match before {
                Some([t, v]) if sample[0] > t => Some(v + (sample[1] - v) * (time - t) / (sample[0] - t)),
                _ => (sample[0] == time).then_some(sample[1]),
            };
            if between.is_empty() && sample[0] >= from {
                between.push([from, cut(from)?]);
            }
            if !between.is_empty() {
                if sample[0] >= to {
                    between.push([to, cut(to)?]);
                    whole = true;
                    break;
                }
                between.push(sample);
            }
            before = Some(sample);
        }
        if !whole {
            return None;
        }
        let (first, last) = (between[0][1], between[between.len() - 1][1]);
        let values = || between.iter().map(|p| p[1]);
        let (mut integral, mut squares) = (0.0, 0.0);
        for pair in between.windows(2) {
            let ([t, a], [u, b]) = (pair[0], pair[1]);
            integral += (a + b) / 2.0 * (u - t);
            squares += (a * a + a * b + b * b) / 3.0 * (u - t);
        }
        let span = to - from;
        let at = if cursors[0] <= cursors[1] { [first, last] } else { [last, first] };
        Some(Self {
            at,
            slope: (span > 0.0).then(|| (last - first) / span),
            min: values().fold(f64::INFINITY, f64::min),
            max: values().fold(f64::NEG_INFINITY, f64::max),
            mean: if span > 0.0 { integral / span } else { first },
            rms: if span > 0.0 { (squares / span).sqrt() } else { first.abs() },
            integral,
        })
    }
}

/// What is worked out, and for which samples: once for each.
#[derive(Debug, Clone, PartialEq)]
struct Ask {
    view: (u64, u64, u64, u64),
    formulas: Vec<Formula>,
    cursors: Option<[f64; 2]>,
    lines: Vec<usize>,
}

/// A formula's line and its unit.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Worked {
    pub trace: Arc<Trace>,
    pub unit: String,
}

#[derive(Debug, Default)]
struct Found {
    /// In the order of the formulas; `None` for one that is wrong.
    formulas: Vec<Option<Worked>>,
    measures: Vec<(LineOf, Option<Measure>)>,
}

#[derive(Default)]
pub struct ScopeMath {
    pub formulas: Vec<Formula>,
    /// The times of the two cursors, s.
    pub cursors: Option<[f64; 2]>,
    found: Found,
    asked: Option<Ask>,
    job: Option<(Job<Found>, Instant)>,
    /// When the last job answered, and how long it had taken.
    rest: Option<(Instant, Duration)>,
}

impl ScopeMath {
    /// What formula `i` comes to, as last worked out.
    pub fn worked(&self, i: usize) -> Option<&Worked> {
        self.found.formulas.get(i)?.as_ref()
    }

    pub fn measure(&self, line: LineOf) -> Option<Measure> {
        self.found.measures.iter().find(|(of, _)| *of == line)?.1
    }
}

fn work(ask: &Ask, rows: &History, signals: &[SignalInfo]) -> Found {
    let mut found = Found::default();
    for (i, formula) in ask.formulas.iter().enumerate() {
        let Ok(parsed) = formula.parse(signals) else {
            found.formulas.push(None);
            continue;
        };
        let values = parsed.over(rows);
        let samples = || rows.iter().zip(&values).map(|(row, v)| [row[0], *v]).filter(|s| s[1].is_finite());
        let mut line = History::new(rows.len());
        samples().for_each(|s| line.push(&s));
        let trace = Arc::new(Thinned::default().trace(&line, 1, 0));
        found.formulas.push(Some(Worked { trace, unit: parsed.unit }));
        if let Some(cursors) = ask.cursors {
            found.measures.push((LineOf::Formula(i), Measure::of(samples(), cursors)));
        }
    }
    for &signal in ask.lines.iter().filter(|_| ask.cursors.is_some()) {
        let samples = rows.iter().filter_map(|row| Some([row[0], *row.get(signal)?]));
        found.measures.push((LineOf::Signal(signal), ask.cursors.and_then(|c| Measure::of(samples, c))));
    }
    found
}

impl Model {
    /// Takes in what was worked out for the scopes and has it worked out anew where the samples, the formulas or the
    /// cursors have changed.
    pub(crate) fn work_scopes(&mut self) {
        if let Some((job, since)) = &self.math.job
            && let Some(done) = answer(job)
        {
            self.math.rest = Some((Instant::now(), since.elapsed()));
            self.math.job = None;
            self.math.found = done.unwrap_or_default();
        }
        if self.math.formulas.is_empty() && self.math.cursors.is_none() {
            if self.math.asked.take().is_some() {
                (self.math.found, self.math.job) = (Found::default(), None);
            }
            return;
        }
        // Live there are new samples in every frame: half of one processor at most.
        if self.math.job.is_some() || self.math.rest.is_some_and(|(at, took)| at.elapsed() < took) {
            return;
        }
        let lines = self.scopes.iter().filter(|s| s.visible).flat_map(|s| s.lines.iter().map(|l| l.signal));
        let ask = Ask {
            view: self.view_key(),
            cursors: self.math.cursors,
            lines: if self.math.cursors.is_some() { lines.collect() } else { Vec::new() },
            formulas: self.math.formulas.clone(),
        };
        if self.math.asked.as_ref() == Some(&ask) {
            return;
        }
        self.math.asked = Some(ask.clone());
        let (rows, signals) = (self.shown_rows(), self.session.signals.clone());
        self.math.job = Some((Job::spawn(move |_| Ok(work(&ask, &rows, &signals))), Instant::now()));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_cursors_measure_what_is_between_them() {
        // v = 2 t at 10 Hz: every figure is known exactly, also between two samples.
        let line = || (0..=20).map(|i| f64::from(i) / 10.0).map(|t| [t, 2.0 * t]);
        let m = Measure::of(line(), [0.25, 1.25]).unwrap();
        let near = |a: f64, b: f64| assert!((a - b).abs() < 1e-12, "{a} for {b}: {m:?}");
        near(m.at[0], 0.5);
        near(m.at[1], 2.5);
        near(m.slope.unwrap(), 2.0);
        near(m.min, 0.5);
        near(m.max, 2.5);
        near(m.mean, 1.5);
        near(m.integral, 1.5);
        // The integral of 4 t^2 from 0.25 to 1.25.
        near(m.rms, (4.0 / 3.0 * (1.25f64.powi(3) - 0.25f64.powi(3))).sqrt());
        // The cursors the other way round: their values change places, what is between them does not.
        let back = Measure::of(line(), [1.25, 0.25]).unwrap();
        assert_eq!((back.at, back.slope, back.integral), ([m.at[1], m.at[0]], m.slope, m.integral));
        // On samples, both at one time, at the ends; and past them there is nothing to measure.
        assert_eq!(Measure::of(line(), [0.5, 1.0]).map(|m| m.at), Some([1.0, 2.0]));
        let one = Measure::of(line(), [0.25, 0.25]).unwrap();
        assert_eq!((one.at, one.slope, one.mean, one.integral), ([0.5, 0.5], None, 0.5, 0.0));
        assert_eq!(Measure::of(line(), [0.0, 2.0]).map(|m| m.at), Some([0.0, 4.0]));
        assert_eq!(Measure::of(line(), [-0.1, 1.0]), None);
        assert_eq!(Measure::of(line(), [1.0, 2.1]), None);
        assert_eq!(Measure::of(std::iter::empty(), [0.0, 1.0]), None);
    }

    /// The model has the formulas and the cursors worked out beside it, and writes the formulas into its CSV file.
    #[test]
    fn the_model_works_formulas_out_and_exports_them() {
        let mut model = Model::new(sim_machines::MACHINES[0], "en");
        let of = |name: &str, text: &str| Formula { name: name.into(), text: text.into(), comma: false };
        model.math.formulas = vec![of("Twice, the time", "2 * time"), of("Wrong", "2 *")];
        let patience = Instant::now();
        while model.history.len() < 200 || model.math.worked(0).is_none() {
            assert!(patience.elapsed().as_secs() < 60);
            model.poll();
            std::thread::sleep(Duration::from_millis(2));
        }
        model.set_frozen(true);
        let rows = model.shown_rows();
        let (first, last) = (rows.iter().next().unwrap()[0], rows.back().unwrap()[0]);
        model.math.cursors = Some([first, last]);
        while model.math.measure(LineOf::Formula(0)).is_none() || model.math.job.is_some() {
            assert!(patience.elapsed().as_secs() < 60);
            model.poll();
            std::thread::sleep(Duration::from_millis(2));
        }
        let worked = model.math.worked(0).unwrap();
        assert_eq!(worked.unit, "s");
        assert!(worked.trace.points.iter().all(|[t, v]| (v - 2.0 * t).abs() < 1e-12) && worked.trace.points.len() > 2);
        assert!(model.math.worked(1).is_none());
        let slope = model.math.measure(LineOf::Formula(0)).unwrap().slope.unwrap();
        assert!((slope - 2.0).abs() < 1e-9, "{slope}");
        let signal = model.scopes.iter().find(|s| s.visible).unwrap().lines[0].signal;
        assert!(model.math.measure(LineOf::Signal(signal)).is_some());

        let folder = std::env::temp_dir().join(format!("sim-app-formulas-{}", std::process::id()));
        std::fs::create_dir_all(&folder).unwrap();
        for (comma, separator) in [(false, ','), (true, ';')] {
            model.units.comma = comma;
            let file = folder.join(format!("{comma}.csv"));
            model.export_traces(&file);
            while model.exporting() {
                assert!(patience.elapsed().as_secs() < 60);
                model.poll();
                std::thread::sleep(Duration::from_millis(2));
            }
            let text = std::fs::read_to_string(&file).unwrap();
            let cells = |line: &str| line.split(separator).map(str::to_string).collect::<Vec<_>>();
            let head = cells(text.lines().next().unwrap());
            assert_eq!(head.last().unwrap(), "Twice  the time[s]");
            assert_eq!(head.len(), model.session.signals.len() + 1);
            let row = cells(text.lines().nth(5).unwrap());
            let value = |cell: &str| cell.replace(',', ".").parse::<f64>().unwrap();
            assert_eq!(row.len(), head.len());
            assert!((value(row.last().unwrap()) - 2.0 * value(&row[0])).abs() < 1e-8);
        }
        std::fs::remove_dir_all(&folder).unwrap();
        // Another machine has other signals and its own time; the formulas stay, as the user's.
        model.set_machine(sim_machines::MACHINES[1]);
        while model.entry.id != sim_machines::MACHINES[1].id {
            assert!(patience.elapsed().as_secs() < 60);
            model.poll();
        }
        assert!(model.math.formulas.len() == 2 && model.math.cursors.is_none());
    }
}
