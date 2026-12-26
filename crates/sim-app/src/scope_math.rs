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
    /// Integrate the linear segments clipped to the cursors. Both cursors and everything
    /// between them must be covered by finite samples. Never bridge a missing value.
    pub fn of(samples: impl Iterator<Item = [f64; 2]>, cursors: [f64; 2]) -> Option<Self> {
        if !cursors.into_iter().all(f64::is_finite) {
            return None;
        }
        let [from, to] = [cursors[0].min(cursors[1]), cursors[0].max(cursors[1])];
        let mut samples = samples.peekable();
        let mut before = None;
        while samples.peek().is_some_and(|s| s[0] < from) {
            before = samples.next();
        }
        let &[t, value] = samples.peek()?;
        let first = if t == from {
            samples.next();
            value
        } else {
            let [prev, v] = before?;
            v + (value - v) * ((from - prev) / (t - prev))
        };
        if !first.is_finite() {
            return None;
        }
        let (mut time, mut last, mut min, mut max) = (from, first, first, first);
        let (mut integral, mut squares) = (0.0, 0.0);
        while time < to {
            let [t, v] = samples.next()?;
            if !t.is_finite() || t <= time || !v.is_finite() {
                return None;
            }
            let dt = t.min(to) - time;
            let end = if t > to { last + (v - last) * (dt / (t - time)) } else { v };
            integral += (last + end) / 2.0 * dt;
            squares += (last * last + last * end + end * end) / 3.0 * dt;
            min = min.min(end);
            max = max.max(end);
            (time, last) = (t, end);
        }
        let span = to - from;
        let at = if cursors[0] <= cursors[1] { [first, last] } else { [last, first] };
        Some(Self {
            at,
            slope: (span > 0.0).then(|| (last - first) / span),
            min,
            max,
            mean: if span > 0.0 { integral / span } else { first },
            rms: if span > 0.0 { (squares / span).sqrt() } else { first.abs() },
            integral,
        })
    }
}

/// The points of a line, in order of time, as a plot of `width` pixels needs them that shows `view` (from, to): of each
/// column of pixels the lowest and the highest, and of what lies outside the view what its bounds and the lines into it
/// need. Of these, those stay out that the line without them passes within `off` of. Drawn whole, ten thousands of
/// points a frame took longer than all the rest of the window. The columns are counted from time 0 and not from the
/// view's edge, so that a peak keeps its place while the view moves on.
pub fn columns(points: &[[f64; 2]], view: [f64; 2], width: f64, off: f64) -> Vec<[f64; 2]> {
    let pixel = (view[1] - view[0]) / width;
    if points.len() as f64 <= 2.0 * width || !(pixel > 0.0 && pixel.is_finite()) {
        return points.to_vec();
    }
    // A pixel or a little less, the same one for a view whose length varies by a sample.
    let step = 2f64.powf((8.0 * pixel.log2()).floor() / 8.0);
    let mut kept = Vec::with_capacity(3 * width as usize);
    let mut at = 0;
    while at < points.len() {
        let time = points[at][0];
        let (outside, until) = match time {
            t if t < view[0] => (true, view[0]),
            t if t > view[1] => (true, f64::INFINITY),
            t => (false, ((t / step).floor() + 1.0) * step),
        };
        // Of equal ones the first counts, and NaN is no extreme (`peak_keeping`).
        let (first, mut low, mut high) = (at, at, at);
        at += 1;
        while at < points.len() && points[at][0] < until {
            let value = points[at][1];
            if value < points[low][1] || points[low][1].is_nan() {
                low = at;
            }
            if value > points[high][1] || points[high][1].is_nan() {
                high = at;
            }
            at += 1;
        }
        let mut of = [low.min(high), low.max(high), first, at - 1];
        let of = if outside { &mut of[..] } else { &mut of[..2] };
        of.sort_unstable();
        for (k, i) in of.iter().enumerate() {
            if k == 0 || *i != of[k - 1] {
                kept.push(points[*i]);
            }
        }
    }
    if off > 0.0 && off.is_finite() { straightened(&kept, off) } else { kept }
}

/// `points` without those that the line through the rest passes within `off` of (the "swinging door" of process data): as
/// long as one line from the last point kept passes all that came since, only the newest of them is held.
fn straightened(points: &[[f64; 2]], off: f64) -> Vec<[f64; 2]> {
    let Some((&first, rest)) = points.split_first() else { return Vec::new() };
    let mut kept = vec![first];
    let (mut from, mut held) = (first, None::<[f64; 2]>);
    // The slopes from `from` that pass all points since.
    let mut door = [f64::NEG_INFINITY, f64::INFINITY];
    for &p in rest {
        let slope = |from: [f64; 2], by: f64| (p[1] + by - from[1]) / (p[0] - from[0]);
        if let Some(last) = held
            && !(door[0]..=door[1]).contains(&slope(from, 0.0))
        {
            kept.push(last);
            (from, door) = (last, [f64::NEG_INFINITY, f64::INFINITY]);
        }
        door = [door[0].max(slope(from, -off)), door[1].min(slope(from, off))];
        held = Some(p);
    }
    kept.extend(held);
    kept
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
    // Keep formula values with their own clock as the live window moves on.
    raw: Arc<[[f64; 2]]>,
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

impl Worked {
    pub(crate) fn detail(&self, view: [f64; 2]) -> Option<Trace> {
        Trace::detail(self.raw.len(), view, |t| self.raw.partition_point(|p| p[0] < t), |i| self.raw[i])
    }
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
        let samples = || rows.iter().zip(&values).map(|(row, v)| [row[0], *v]);
        let mut line = History::new(rows.len());
        samples().for_each(|s| line.push(&s));
        let trace = Arc::new(Thinned::default().trace(&line, 1, 0));
        let raw = if rows.len() > 2 * crate::runs::PLOT_BUCKETS { samples().collect() } else { Arc::default() };
        found.formulas.push(Some(Worked { trace, raw, unit: parsed.unit }));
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
    fn cursors_do_not_interpolate_across_missing_samples() {
        for missing in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let samples = [[0.0, 0.0], [1.0, missing], [2.0, 4.0], [3.0, 6.0]];
            let measure = |at| Measure::of(samples.into_iter(), at);
            assert_eq!(measure([0.0, 3.0]), None);
            assert_eq!(measure([1.5, 2.5]), None);
            assert_eq!(measure([0.0, 0.5]), None);
            assert_eq!(measure([1.0, 1.0]), None);
            assert_eq!(measure([2.0, 3.0]).unwrap().integral, 5.0);
            assert_eq!(measure([0.0, 0.0]).unwrap().mean, 0.0);
        }
    }

    #[test]
    fn a_formula_undefined_inside_the_cursors_has_no_integral() {
        let mut rows = History::new(3);
        for time in [0.0, 1.0, 2.0] {
            rows.push(&[time]);
        }
        let ask = Ask {
            view: (0, 0, 0, 0),
            formulas: vec![Formula { name: "ratio".into(), text: "1 / (time - 1)".into(), comma: false }],
            cursors: Some([0.0, 2.0]),
            lines: vec![],
        };
        let found = work(&ask, &rows, &[SignalInfo::new("time", "owner", "time", "s")]);
        let trace = &found.formulas[0].as_ref().unwrap().trace;
        assert_eq!(trace.segments().collect::<Vec<_>>(), [&[[0.0, -1.0]], &[[2.0, 1.0]]]);
        assert_eq!(trace.stats.unwrap().rms, 1.0);
        assert_eq!(found.measures, [(LineOf::Formula(0), None)]);
    }

    /// By hand: 5 s at 1 kHz over 500 pixels are 10 samples a column, of which two stay; a single sample's peak stays with
    /// its time and value, the ends stay, and a second later the peak is the same point. Zoomed to a tenth, the samples in
    /// view are all there (500 for 500 pixels) and the ends outside too.
    #[test]
    fn a_line_has_two_points_for_a_pixel_and_keeps_its_peaks() {
        let line = |from: usize| -> Vec<[f64; 2]> {
            let value = |i: usize| if i == 3210 { 9.0 } else { (i as f64 * 0.01).sin() };
            (from..from + 5000).map(|i| [i as f64 * 1e-3, value(i)]).collect()
        };
        for from in [0, 1000] {
            let points = line(from);
            let kept = columns(&points, [points[0][0], points[4999][0]], 500.0, 0.0);
            assert!((900..=1110).contains(&kept.len()), "{}", kept.len());
            assert!(kept.contains(&[3.21, 9.0]));
            assert!(kept.is_sorted_by(|a, b| a[0] < b[0]));
            assert!(kept[0][0] - points[0][0] <= 0.01 && points[4999][0] - kept[kept.len() - 1][0] <= 0.01);
        }
        let points = line(0);
        let near = columns(&points, [3.0, 3.5], 500.0, 0.0);
        assert!(points[3000..=3500].iter().all(|p| near.contains(p)));
        assert_eq!((near[0], near[near.len() - 1]), (points[0], points[4999]));
        assert!(near.len() <= 501 + 8, "{}", near.len());
        // A sine of 1 over 5 s with 8 half waves, as a chord of a circle: within e of an arc of curvature k a chord is
        // sqrt(8 e / k) long, at the crests (k = 100) 0.02 s for e = 0.005; so some 250 pieces at most, not 1000, with the peak.
        let few = columns(&points, [0.0, 4.999], 500.0, 0.005);
        assert!((60..=250).contains(&few.len()) && few.contains(&[3.21, 9.0]), "{}", few.len());
        let line_at = |t: f64| {
            let k = few.partition_point(|p| p[0] < t).clamp(1, few.len() - 1);
            let ([a, u], [b, v]) = (few[k - 1], few[k]);
            u + (v - u) * (t - a) / (b - a)
        };
        for p in columns(&points, [0.0, 4.999], 500.0, 0.0) {
            assert!((line_at(p[0]) - p[1]).abs() <= 0.005 + 1e-9, "{p:?}");
        }
        assert_eq!(columns(&points, [0.0, 0.0], 500.0, 0.0), points, "a plot not laid out yet");
    }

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
