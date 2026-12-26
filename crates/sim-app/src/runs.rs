//! Runs kept side by side for comparing them: the live session's scopes, the ghost run beside it, an analysed cycle,
//! a path that was run, a replayed trace, and the cycle of another config or machine. Each holds every signal it has,
//! sampled once per millisecond, with the time counted from its start. Runs of different machines are compared by
//! quantity (`Channel`): a motor's torque, speed and following error by the motor's place in the machine's list, and
//! the tool's position error. The views draw what this module gives them; it draws nothing itself.

use crate::model::Stats;
use sim_components::Sim;
use sim_components::analysis::Verdict;
use sim_components::charts::{self, TorqueSpeed};
use sim_components::drive::DriveParams;
use sim_core::{AxisInfo, MotorInfo, SignalInfo};
use std::borrow::Cow;
use std::collections::VecDeque;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering::Relaxed};

pub use sim_components::report::peak_keeping;

/// At most this many stretches a drawn line is cut into (`peak_keeping`): two points each, some six thousand a line.
pub const PLOT_BUCKETS: usize = 3000;
/// How many poses along a run its modes are asked at (`Run::rated`): the start, the end and evenly between.
pub const MODE_POSES: usize = 5;

/// The points of a line for a plot: every point where there are few, else the lowest and highest of each of
/// `PLOT_BUCKETS` stretches, so that a peak one sample wide still shows.
pub fn plot_line(n: usize, point: impl Fn(usize) -> [f64; 2]) -> Vec<[f64; 2]> {
    peak_keeping(n, point, PLOT_BUCKETS)
}

/// How many rows one block of `History` has.
const BLOCK: usize = 1024;

/// The samples of a session: a row of every signal per sample, the newest `capacity` kept. They are in blocks that a
/// copy shares, so that keeping a minute of them (a hundred megabytes) costs the window nothing, and no block moves as
/// the history grows.
#[derive(Debug, Clone)]
pub struct History {
    blocks: VecDeque<Arc<Vec<f64>>>,
    width: usize,
    capacity: usize,
    /// The row of the oldest sample in the first block.
    head: usize,
    len: usize,
    /// Samples pushed since the start, dropped ones too: changes with every sample, for caches.
    pushed: u64,
    /// Tells one history's samples from another's; a copy has the same ones.
    id: u64,
}

impl History {
    pub fn new(capacity: usize) -> Self {
        static NEXT: AtomicU64 = AtomicU64::new(1);
        let id = NEXT.fetch_add(1, Relaxed);
        Self { blocks: VecDeque::new(), width: 0, capacity: capacity.max(1), head: 0, len: 0, pushed: 0, id }
    }

    /// Adds the newest sample; past `capacity` the oldest goes. A row of another width than the ones before (another
    /// machine) starts the buffer anew.
    pub fn push(&mut self, row: &[f64]) {
        if row.len() != self.width {
            *self = Self { pushed: self.pushed, width: row.len(), ..Self::new(self.capacity) };
        }
        if (self.head + self.len).is_multiple_of(BLOCK) {
            self.blocks.push_back(Arc::new(Vec::with_capacity(BLOCK * self.width)));
        }
        if let Some(block) = self.blocks.back_mut() {
            // (A copy that shares the block keeps it as it is.)
            Arc::make_mut(block).extend_from_slice(row);
        }
        self.pushed += 1;
        self.len += 1;
        self.drop_oldest(self.len.saturating_sub(self.capacity));
    }

    fn drop_oldest(&mut self, count: usize) {
        (self.head, self.len) = (self.head + count, self.len - count);
        self.blocks.drain(..self.head / BLOCK);
        self.head %= BLOCK;
    }

    fn row(&self, i: usize) -> &[f64] {
        let i = self.head + i;
        &self.blocks[i / BLOCK][i % BLOCK * self.width..][..self.width]
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub fn pushed(&self) -> u64 {
        self.pushed
    }

    pub fn id(&self) -> u64 {
        self.id
    }

    /// The `i`-th sample, oldest first.
    pub fn get(&self, i: usize) -> Option<&[f64]> {
        (i < self.len).then(|| self.row(i))
    }

    pub fn back(&self) -> Option<&[f64]> {
        self.len.checked_sub(1).and_then(|i| self.get(i))
    }

    pub fn iter(&self) -> impl DoubleEndedIterator<Item = &[f64]> + ExactSizeIterator + Clone {
        (0..self.len).map(|i| self.row(i))
    }

    /// Interpolate a continuous signal at the displayed scene's timestamp.
    /// No end extension, no look-ahead at an exact sample, no bridging a gap.
    pub fn value_at(&self, time: f64, column: usize) -> Option<f64> {
        if !time.is_finite() {
            return None;
        }
        let i = self.first_at(time);
        let b = self.get(i)?;
        let y = *b.get(column)?;
        let value = if b[0] == time {
            y
        } else {
            let a = self.get(i.checked_sub(1)?)?;
            let x = *a.get(column)?;
            x + (y - x) * ((time - a[0]) / (b[0] - a[0]))
        };
        value.is_finite().then_some(value)
    }

    /// The first sample whose time (column 0) is at or after `time`.
    pub fn first_at(&self, time: f64) -> usize {
        let (mut low, mut high) = (0, self.len);
        while low < high {
            let mid = (low + high) / 2;
            if self.row(mid)[0] < time {
                low = mid + 1;
            } else {
                high = mid;
            }
        }
        low
    }

    /// The samples from `from` on, as a history of their own.
    pub fn tail(&self, from: usize) -> Self {
        let mut out = self.clone();
        out.drop_oldest(from.min(self.len));
        out
    }

    /// Its last `seconds`.
    pub fn last_seconds(&self, seconds: f64) -> Self {
        self.tail(self.first_at(self.back().map_or(0.0, |row| row[0] - seconds)))
    }
}

/// What a stretch of a trace comes to: its lowest and its highest sample (time, value) and the sum of its squares.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Stretch {
    low: [f64; 2],
    high: [f64; 2],
    squares: f64,
}

impl Stretch {
    fn of([time, value]: [f64; 2]) -> Self {
        let value = if value.is_finite() { value } else { f64::NAN };
        Self { low: [time, value], high: [time, value], squares: value * value }
    }

    /// With the stretch right after it. Of equal samples the first counts, and NaN is no extreme (`peak_keeping`).
    fn and(self, next: Self) -> Self {
        let low = if next.low[1] < self.low[1] || self.low[1].is_nan() { next.low } else { self.low };
        let high = if next.high[1] > self.high[1] || self.high[1].is_nan() { next.high } else { self.high };
        Self { low, high, squares: self.squares + next.squares }
    }
}

/// A signal over the scopes' window: its points for a plot and what it did there.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Trace {
    /// Every sample where there are few, else the lowest and highest of each stretch, as `plot_line` has them.
    pub points: Vec<[f64; 2]>,
    /// Points after gaps begin new lines, even when thinning removed the missing samples.
    breaks: Vec<usize>,
    /// Window statistics over the finite samples.
    pub stats: Option<Stats>,
}

impl Trace {
    /// Recover original samples once the interval fits in the point budget.
    /// Include a neighbour at each edge, so lines can be clipped correctly.
    pub(crate) fn detail(
        n: usize,
        view: [f64; 2],
        first: impl Fn(f64) -> usize,
        at: impl Fn(usize) -> [f64; 2],
    ) -> Option<Self> {
        if n <= 2 * PLOT_BUCKETS || !view[0].is_finite() || !view[1].is_finite() || view[0] >= view[1] {
            return None;
        }
        let start = first(view[0]).saturating_sub(1);
        let end = (first(view[1].next_up()) + 1).min(n);
        if end.saturating_sub(start) > 2 * PLOT_BUCKETS + 2 {
            return None;
        }
        let mut line = Self { points: Vec::with_capacity(end.saturating_sub(start)), ..Default::default() };
        let mut gap = false;
        for i in start..end {
            let point = at(i);
            if point[1].is_finite() {
                if gap && !line.points.is_empty() {
                    line.breaks.push(line.points.len());
                }
                line.points.push(point);
            }
            gap = !point[1].is_finite();
        }
        Some(line)
    }

    pub fn segments(&self) -> impl Iterator<Item = &[[f64; 2]]> {
        let mut start = 0;
        self.breaks
            .iter()
            .copied()
            .chain([self.points.len()])
            .map(move |end| {
                let segment = &self.points[start..end];
                start = end;
                segment
            })
            .filter(|s| !s.is_empty())
    }
}

/// Works out a signal's `Trace` over a window that moves on with the samples, from what is new in it alone: a minute
/// of samples for every line and frame took longer than the frame has. The window is cut into stretches of a power of
/// two of samples, counted from the history's start and not the window's, so that a stretch once worked out stays as it
/// is; `PLOT_BUCKETS` of them at most, and each sample its own where they are few.
#[derive(Debug, Default)]
pub struct Thinned {
    history: u64,
    /// Samples per stretch, the number of the first one kept, and the whole stretches.
    every: u64,
    first: u64,
    whole: VecDeque<Stretch>,
}

impl Thinned {
    /// The trace of `signal`, always the same for one `Thinned`, over the samples of `rows` from `from` on.
    pub fn trace(&mut self, rows: &History, signal: usize, from: usize) -> Trace {
        let n = rows.len().saturating_sub(from) as u64;
        // The samples by their numbers since the history's start.
        let oldest = rows.pushed() - rows.len() as u64;
        let (start, end) = (oldest + from as u64, rows.pushed());
        let over = |numbers: std::ops::Range<u64>| {
            let row = |k: u64| rows.row((k - oldest) as usize);
            numbers.map(|k| Stretch::of([row(k)[0], row(k)[signal]])).reduce(Stretch::and)
        };
        // A window of whole seconds holds a sample more or less from frame to frame: not at the edge of a size, which
        // would have all of it worked out anew each time.
        let about = n.saturating_sub(16);
        let few = about <= 2 * PLOT_BUCKETS as u64;
        let every = if few { 1 } else { about.div_ceil(PLOT_BUCKETS as u64).next_power_of_two() };
        if self.history != rows.id() || every < self.every {
            *self = Self { history: rows.id(), every, ..Self::default() };
        }
        while self.every < every {
            // Two stretches make one of the next size.
            if !self.first.is_multiple_of(2) && self.whole.pop_front().is_some() {
                self.first += 1;
            }
            self.whole = self.whole.make_contiguous().as_chunks().0.iter().map(|[a, b]| a.and(*b)).collect();
            (self.first, self.every) = (self.first / 2, self.every * 2);
        }
        // The whole stretches of the window: from its first one on, and up to the newest sample.
        let (first, last) = (start.div_ceil(every), end / every);
        let gone = first.saturating_sub(self.first).min(self.whole.len() as u64);
        self.whole.drain(..gone as usize);
        if self.whole.is_empty() || self.first > first {
            (self.whole, self.first) = (VecDeque::new(), first);
        } else {
            self.first += gone;
        }
        self.whole.truncate(last.saturating_sub(self.first) as usize);
        for k in self.first + self.whole.len() as u64..last {
            self.whole.extend(over(k * every..(k + 1) * every));
        }
        // What is left at the window's two ends.
        let (before, after) = if first <= last { (first * every, last * every) } else { (end, end) };
        let (head, tail) = (over(start..before), over(after..end));
        let stretches = || head.iter().chain(&self.whole).chain(&tail);
        let mut points = Vec::with_capacity(if few { n as usize } else { 2 * self.whole.len() + 4 });
        for s in stretches() {
            let (a, b) = if s.low[0] <= s.high[0] { (s.low, s.high) } else { (s.high, s.low) };
            points.push(a);
            if a[0] != b[0] {
                points.push(b);
            }
        }
        let (min, max, squares) = stretches().fold((f64::INFINITY, f64::NEG_INFINITY, 0.0), |(min, max, sum), s| {
            (min.min(s.low[1]), max.max(s.high[1]), sum + s.squares)
        });
        let mut breaks = Vec::new();
        let (squares, count) = if squares.is_nan() {
            // Only a trace with gaps needs the original times of missing samples.
            points.retain(|p| p[1].is_finite());
            let (mut sum, mut count, mut gap) = (0.0, 0, false);
            for row in rows.iter().skip(from) {
                let v = row[signal];
                if v.is_finite() {
                    if gap {
                        let at = points.partition_point(|p| p[0] < row[0]);
                        if at > 0 && at < points.len() && breaks.last() != Some(&at) {
                            breaks.push(at);
                        }
                    }
                    sum += v * v;
                    count += 1;
                }
                gap = !v.is_finite();
            }
            (sum, count)
        } else {
            (squares, n)
        };
        Trace { points, breaks, stats: (count > 0).then(|| Stats { min, max, rms: (squares / count as f64).sqrt() }) }
    }
}

/// Where a run came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RunKind {
    /// The scopes' time window of the live session.
    Live,
    /// The window of the run beside it with one effect switched (the 3D view's ghost).
    Ghost,
    /// The configured cycle, as the analysis measures it (its second pass).
    Cycle,
    /// A path that was planned and run.
    Path,
    /// A trace from a file, or its replay.
    Trace,
}

impl RunKind {
    /// Its label's translation key.
    pub fn key(self) -> &'static str {
        match self {
            Self::Live => "ui-run-live",
            Self::Ghost => "ui-run-ghost",
            Self::Cycle => "ui-run-cycle",
            Self::Path => "ui-run-path",
            Self::Trace => "ui-run-trace",
        }
    }
}

/// One run: every signal it has, once per millisecond, the time from its start.
#[derive(Debug, Clone)]
pub struct Run {
    /// What the user reads: what was changed against the config shown, or the file.
    pub label: String,
    pub kind: RunKind,
    /// The machine's id.
    pub machine: &'static str,
    pub signals: Vec<SignalInfo>,
    /// The motors' ids, in the machine's order: how `Channel::motor` finds a motor's signals.
    pub motors: Vec<String>,
    /// Per motor its drive's rated (S1) and peak torque in N m, for the utilisation; empty where not known (a trace).
    pub ratings: Vec<(f64, f64)>,
    /// Per motor its drive, for the torque-speed chart and the utilisation (`charts`); empty where not known (a trace).
    pub drives: Vec<DriveParams>,
    /// The machine's resonances in Hz (`Machine::modes`) at the poses of `modes_along`, all of them, marked in the
    /// spectrum: a mode that moves with the pose is a band of lines.
    pub modes: Vec<f64>,
    /// The resonances at a few poses along the run: (time in s from its start, Hz), the start first.
    pub modes_along: Vec<(f64, Vec<f64>)>,
    /// For an analysed cycle or path: the tool's distance to the path every millisecond as the analysis measured it
    /// (`CycleLoad::path_error_series`, [time, place m, turn rad]); empty otherwise.
    pub off_path: Vec<[f64; 3]>,
    /// Per signal its values, the first the time in s from the run's start.
    pub columns: Vec<Vec<f64>>,
    /// The checks, for a run that was judged (a cycle or a path).
    pub verdicts: Option<Vec<Verdict>>,
}

impl Run {
    /// A run from rows of samples as the simulation gives them (`Sim::sample`), the time counted from the first.
    pub fn from_rows<'a>(
        label: String,
        kind: RunKind,
        machine: &'static str,
        signals: Vec<SignalInfo>,
        motors: &[MotorInfo],
        rows: impl IntoIterator<Item = &'a [f64]>,
    ) -> Self {
        let mut columns = vec![Vec::new(); signals.len()];
        for row in rows {
            columns.iter_mut().zip(row).for_each(|(column, v)| column.push(*v));
        }
        if let Some(&start) = columns.first().and_then(|time| time.first()) {
            columns[0].iter_mut().for_each(|t| *t -= start);
        }
        let motors = motors.iter().map(|m| m.id.to_string()).collect();
        Self {
            label,
            kind,
            machine,
            signals,
            motors,
            ratings: Vec::new(),
            drives: Vec::new(),
            modes: Vec::new(),
            modes_along: Vec::new(),
            off_path: Vec::new(),
            columns,
            verdicts: None,
        }
    }

    /// A trace (measured, or its replay) as a run: per motor its angle, speed, torque and following error.
    pub fn from_trace(
        label: String,
        machine: &'static str,
        motors: &[MotorInfo],
        trace: &sim_components::trace::Trace,
    ) -> Self {
        let mut signals = vec![SignalInfo::new("time", "group-sim", "quantity-time", "s")];
        let mut columns = vec![trace.time.iter().map(|t| t - trace.time.first().unwrap_or(&0.0)).collect()];
        for (motor, m) in motors.iter().zip(&trace.motors) {
            let named = |name: &str, unit: &str| {
                let quantity = format!("quantity-{}", name.replace('_', "-"));
                SignalInfo::new(format!("motor.{}.{name}", motor.id), motor.key, &quantity, unit)
            };
            signals.extend([
                named("angle", "rad"),
                named("speed", "rad/s"),
                named("torque", "N m"),
                named("following_error", "rad"),
            ]);
            columns.extend([m.angle.clone(), m.speed.clone(), m.torque.clone(), m.following_error()]);
        }
        let motors = motors.iter().map(|m| m.id.to_string()).collect();
        Self {
            label,
            kind: RunKind::Trace,
            machine,
            signals,
            motors,
            ratings: Vec::new(),
            drives: Vec::new(),
            modes: Vec::new(),
            modes_along: Vec::new(),
            off_path: Vec::new(),
            columns,
            verdicts: None,
        }
    }

    /// With what `sim`, of the machine and config the run is of, says about them: per motor its rated and peak torque
    /// and its drive, and the machine's resonances along the run. The modes are asked at `MODE_POSES` poses along the
    /// run (its start, its end and between), read from the tool's position signals, each with the payload as the run's
    /// signal `payload` has it there (the machine is left with the run's last); a run without them (a trace) has the
    /// modes at the pose `sim` stands at.
    pub fn rated(self, sim: &mut Sim) -> Self {
        let drives: Vec<DriveParams> =
            (0..sim.machine.motors().len()).map(|k| sim.control.drive_params_of(k).clone()).collect();
        let axes = sim.machine.axes().to_vec();
        let columns: Option<Vec<&[f64]>> =
            axes.iter().map(|a| self.column(&format!("axis.{}.position", a.id)).filter(|c| !c.is_empty())).collect();
        let payload = self.column("payload").filter(|c| !c.is_empty());
        let at = |i: usize| -> Option<(f64, Vec<f64>, Option<bool>)> {
            let columns = columns.as_ref()?;
            let held = payload.map(|c| c[i.min(c.len() - 1)] != 0.0);
            Some((
                self.time().get(i).copied().unwrap_or(0.0),
                columns.iter().map(|c| c[i.min(c.len() - 1)]).collect(),
                held,
            ))
        };
        let last = columns.as_ref().and_then(|c| c.first()).map_or(0, |c| c.len() - 1);
        let mut poses: Vec<_> = (0..MODE_POSES).filter_map(|n| at(last * n / (MODE_POSES - 1))).collect();
        if poses.is_empty() {
            let (mut pose, mut rate) = (vec![0.0; axes.len()], vec![0.0; axes.len()]);
            sim.machine.tool_state(&sim.state, &mut pose, &mut rate);
            poses.push((0.0, pose, None));
        }
        let modes_along: Vec<(f64, Vec<f64>)> = poses
            .iter()
            .map(|(t, pose, held)| {
                if let Some(held) = held {
                    sim.machine.set_payload_attached(*held);
                }
                (*t, sim.machine.modes(pose).iter().map(|m| m.hz).collect())
            })
            .collect();
        if let Some(held) = poses.last().and_then(|p| p.2) {
            sim.machine.set_payload_attached(held);
        }
        let mut modes: Vec<f64> = modes_along.iter().flat_map(|(_, hz)| hz.iter().copied()).collect();
        modes.sort_by(f64::total_cmp);
        modes.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
        Self {
            ratings: drives.iter().map(|d| (d.rated_torque, d.peak_torque)).collect(),
            drives,
            modes,
            modes_along,
            ..self
        }
    }

    /// Per motor its torque-speed chart from its own drive, at the lowest DC link voltage the run saw
    /// (`charts::dc_link_of`); empty where the run knows no drives.
    pub fn torque_speed(&self) -> Vec<TorqueSpeed> {
        self.drives
            .iter()
            .zip(&self.motors)
            .map(|(d, id)| {
                charts::torque_speed(d, charts::dc_link_of(d, self.column(&format!("motor.{id}.dc_link_voltage"))))
            })
            .collect()
    }

    pub fn time(&self) -> &[f64] {
        &self.columns[0]
    }

    /// The signal of this id, if the run has it.
    pub fn column(&self, id: &str) -> Option<&[f64]> {
        Some(&self.columns[self.signals.iter().position(|s| s.id == id)?])
    }

    /// The values of one quantity over the run, if the run has it: a motor's own signal, or the tool's position
    /// error, the length of the axes' following errors over the axes in metres (`Channel`).
    pub fn channel(&self, channel: Channel) -> Option<Cow<'_, [f64]>> {
        match channel.quantity.signal() {
            Some(name) => self.column(&format!("motor.{}.{name}", self.motors.get(channel.motor)?)).map(Cow::Borrowed),
            None => {
                let errors = self.tool_errors();
                (!errors.is_empty()).then(|| {
                    Cow::Owned(
                        (0..self.time().len())
                            .map(|i| errors.iter().map(|e| e[i] * e[i]).sum::<f64>().sqrt())
                            .collect(),
                    )
                })
            }
        }
    }

    /// Per axis in metres the tool's position error, the plan now less the actual position (`charts::axis_errors`, as
    /// the Views tab and the analysis have it); a run without setpoints gets the drives' following errors instead
    /// (`tool_error_is_motor_side`).
    fn tool_errors(&self) -> Vec<Cow<'_, [f64]>> {
        // The encoder-side following error misses belt stretch and compliance; the plan less the position does not.
        let real: Vec<Cow<[f64]>> =
            charts::axis_errors(&self.signals, &self.columns, "m").into_iter().map(|(e, _)| Cow::Owned(e)).collect();
        if !real.is_empty() {
            return real;
        }
        let signals = self.signals.iter().zip(&self.columns);
        signals
            .filter(|(s, _)| s.id.starts_with("axis.") && s.id.ends_with(".following_error") && s.unit == "m")
            .map(|(_, c)| Cow::Borrowed(c.as_slice()))
            .collect()
    }

    /// Whether the tool's error of this run is only the drives' following error (no setpoint signals to compare).
    pub fn tool_error_is_motor_side(&self) -> bool {
        let real = self
            .signals
            .iter()
            .any(|s| s.id.starts_with("axis.") && s.id.ends_with(".position_setpoint") && s.unit == "m");
        !real && !self.tool_errors().is_empty()
    }

    /// The channels this run has, motor after motor in the order of `Quantity::ALL`, then the tool's error.
    pub fn channels(&self) -> Vec<Channel> {
        let mut out: Vec<Channel> = (0..self.motors.len())
            .flat_map(|motor| Quantity::ALL[..3].iter().map(move |&quantity| Channel { quantity, motor }))
            .filter(|c| self.channel(*c).is_some())
            .collect();
        let tool = Channel { quantity: Quantity::ToolError, motor: 0 };
        out.extend(self.channel(tool).map(|_| tool));
        out
    }

    /// The key figures (see `Figures`).
    pub fn figures(&self) -> Figures {
        let time = self.time();
        let duration = time.last().copied().unwrap_or(0.0);
        let peak = |v: &[f64]| v.iter().fold(0f64, |p, x| p.max(x.abs()));
        let rms =
            |v: &[f64]| if v.is_empty() { 0.0 } else { (v.iter().map(|x| x * x).sum::<f64>() / v.len() as f64).sqrt() };
        let of = |quantity: Quantity, motor: usize| self.channel(Channel { quantity, motor });
        let motors = (0..self.motors.len())
            .map(|k| {
                let torque = of(Quantity::Torque, k).unwrap_or_default();
                let error = of(Quantity::FollowingError, k).unwrap_or_default();
                let speed = of(Quantity::Speed, k).unwrap_or_default();
                let (peak_torque, rms_torque) = (peak(&torque), rms(&torque));
                let utilisation = self.ratings.get(k).map(|&(rated, top)| (rms_torque / rated, peak_torque / top));
                // The electrical energy the motor drew, net of what it gave back, by the trapezoid rule.
                let power = self.column(&format!("motor.{}.electrical_power", self.motors[k]));
                let energy = power
                    .map(|p| time.windows(2).zip(p.windows(2)).map(|(t, p)| (t[1] - t[0]) * (p[0] + p[1]) / 2.0).sum());
                MotorFigures {
                    peak_torque,
                    rms_torque,
                    peak_speed: peak(&speed),
                    peak_error: peak(&error),
                    rms_error: rms(&error),
                    utilisation,
                    energy,
                }
            })
            .collect();
        let tool = self.channel(Channel { quantity: Quantity::ToolError, motor: 0 });
        let verdicts =
            self.verdicts.as_ref().map(|v| (v.iter().filter(|v| v.ok).count(), v.iter().filter(|v| !v.ok).count()));
        Figures {
            duration,
            motors,
            tool_error_peak: tool.as_deref().map(peak),
            tool_error_rms: tool.as_deref().map(rms),
            verdicts,
        }
    }
}

/// What a motor did over a run.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotorFigures {
    /// In N m.
    pub peak_torque: f64,
    pub rms_torque: f64,
    /// In rad/s.
    pub peak_speed: f64,
    /// The motor's following error, in rad.
    pub peak_error: f64,
    pub rms_error: f64,
    /// RMS torque over the rated torque and peak torque over the drive's peak, where the drive is known.
    pub utilisation: Option<(f64, f64)>,
    /// Electrical energy drawn net in J, where the run has the power.
    pub energy: Option<f64>,
}

/// A run's key figures for the compare panel.
#[derive(Debug, Clone, PartialEq)]
pub struct Figures {
    pub duration: f64,
    pub motors: Vec<MotorFigures>,
    /// The tool's position error (`Quantity::ToolError`) in m, where the run has it.
    pub tool_error_peak: Option<f64>,
    pub tool_error_rms: Option<f64>,
    /// Checks passed and failed, for a run that was judged.
    pub verdicts: Option<(usize, usize)>,
}

/// A quantity compared across runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Quantity {
    Torque,
    Speed,
    FollowingError,
    /// The tool's position error: the length of the axes' following errors (those in metres).
    ToolError,
}

impl Quantity {
    pub const ALL: [Self; 4] = [Self::Torque, Self::Speed, Self::FollowingError, Self::ToolError];

    /// The motor signal's name after `motor.<id>.`; `None` for the tool's error, which is worked out.
    pub fn signal(self) -> Option<&'static str> {
        match self {
            Self::Torque => Some("torque"),
            Self::Speed => Some("speed"),
            Self::FollowingError => Some("following_error"),
            Self::ToolError => None,
        }
    }

    pub const fn unit(self) -> &'static str {
        match self {
            Self::Torque => "N m",
            Self::Speed => "rad/s",
            Self::FollowingError => "rad",
            Self::ToolError => "m",
        }
    }

    /// Its label's translation key.
    pub fn key(self) -> &'static str {
        match self {
            Self::Torque => "quantity-torque",
            Self::Speed => "quantity-speed",
            Self::FollowingError => "quantity-following-error",
            Self::ToolError => "ui-run-tool-error",
        }
    }
}

/// One quantity of one motor (the motor's place in its machine's list; ignored for the tool's error). Two runs are
/// compared on the channels both have: of two machines with two and four motors, motors 0 and 1.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Channel {
    pub quantity: Quantity,
    pub motor: usize,
}

/// One channel of two runs on the first's time: the second's values linearly between its samples, and the first less
/// the second. Over the time both have; where one is longer, its rest is not compared.
#[derive(Debug, Clone, PartialEq)]
pub struct Aligned {
    pub time: Vec<f64>,
    pub a: Vec<f64>,
    pub b: Vec<f64>,
    pub difference: Vec<f64>,
}

/// `a` and `b` on `a`'s time, both counted from their start (see `Aligned`); `None` where either lacks the channel.
pub fn align(a: &Run, b: &Run, channel: Channel) -> Option<Aligned> {
    let (va, vb) = (a.channel(channel)?, b.channel(channel)?);
    let (ta, tb) = (a.time(), b.time());
    let mut out = Aligned { time: Vec::new(), a: Vec::new(), b: Vec::new(), difference: Vec::new() };
    for at in sim_components::trace::time_matches(ta.iter().copied(), tb.iter().copied()) {
        let x = va[at.row];
        let y = at.value(|i| vb[i]);
        out.time.push(ta[at.row]);
        out.a.push(x);
        out.b.push(y);
        out.difference.push(x - y);
    }
    (!out.time.is_empty()).then_some(out)
}

/// How many runs the store keeps; the oldest goes for a newer one.
pub const MAX_RUNS: usize = 8;

/// The runs kept for comparing, oldest first, and which of them is the reference the others are compared with.
#[derive(Debug, Clone, Default)]
pub struct RunStore {
    runs: Vec<(Run, bool)>,
    reference: usize,
    /// Counts every change, for a cache of what is worked out from the store.
    version: u64,
}

impl RunStore {
    /// Keeps a run, shown; past `MAX_RUNS` the oldest goes (the reference stays the same run where it can). A run of
    /// the same kind, machine and label (the same config run again) takes the place of the one before.
    pub fn add(&mut self, run: Run) {
        self.version += 1;
        let same = |kept: &Run| kept.label == run.label && kept.kind == run.kind && kept.machine == run.machine;
        if let Some(kept) = self.runs.iter_mut().find(|(kept, _)| same(kept)) {
            kept.0 = run;
            return;
        }
        if self.runs.len() == MAX_RUNS {
            self.remove(0);
        }
        self.runs.push((run, true));
    }

    pub fn remove(&mut self, i: usize) {
        if i < self.runs.len() {
            self.version += 1;
            self.runs.remove(i);
            if self.reference > i || self.reference >= self.runs.len() {
                self.reference = self.reference.saturating_sub(1);
            }
        }
    }

    pub fn clear(&mut self) {
        *self = Self { version: self.version + 1, ..Self::default() };
    }

    /// Changes with every change of the store.
    pub fn version(&self) -> u64 {
        self.version
    }

    pub fn len(&self) -> usize {
        self.runs.len()
    }

    pub fn is_empty(&self) -> bool {
        self.runs.is_empty()
    }

    pub fn get(&self, i: usize) -> Option<&Run> {
        self.runs.get(i).map(|(run, _)| run)
    }

    pub fn iter(&self) -> impl Iterator<Item = &Run> {
        self.runs.iter().map(|(run, _)| run)
    }

    /// Whether run `i` is drawn.
    pub fn shown(&self, i: usize) -> bool {
        self.runs.get(i).is_some_and(|(_, shown)| *shown)
    }

    pub fn set_shown(&mut self, i: usize, shown: bool) {
        if let Some(run) = self.runs.get_mut(i) {
            self.version += 1;
            run.1 = shown;
        }
    }

    pub fn reference(&self) -> usize {
        self.reference
    }

    pub fn set_reference(&mut self, i: usize) {
        if i < self.runs.len() {
            self.version += 1;
            self.reference = i;
        }
    }

    /// The run `i` against the reference on one channel (`align`): `None` for the reference itself and where either
    /// lacks the channel.
    pub fn against_reference(&self, i: usize, channel: Channel) -> Option<Aligned> {
        (i != self.reference).then(|| align(self.get(i)?, self.get(self.reference)?, channel)).flatten()
    }
}

/// The colour slot of a signal's owner, the same in every plot: an axis by its place in the machine's axes, a motor by
/// its place in its motors (as plots of one value per motor colour them), anything else after those by its place
/// among the other owners of `signals`. So motor 2 has one colour in the scopes, the torque-speed plot, the sweep and
/// the run comparison.
pub fn owner_slot(owner_key: &str, signals: &[SignalInfo], axes: &[AxisInfo], motors: &[MotorInfo]) -> usize {
    if let Some(k) = motors.iter().position(|m| m.key == owner_key) {
        return k;
    }
    if let Some(i) = axes.iter().position(|a| a.key == owner_key) {
        return i;
    }
    let mut others: Vec<&str> = Vec::new();
    for s in signals {
        let own = s.owner_key.as_str();
        if !others.contains(&own) && !motors.iter().any(|m| m.key == own) && !axes.iter().any(|a| a.key == own) {
            others.push(own);
        }
    }
    axes.len().max(motors.len()) + others.iter().position(|o| *o == owner_key).unwrap_or(0)
}

/// The units the plots and tables show speeds and lengths in: rpm in place of rad/s, mm in place of m. Off, a
/// value keeps its SI unit, which the scopes scale by an SI prefix to a readable size (`display_scale`).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Units {
    pub rpm: bool,
    pub mm: bool,
    /// Copied tables and exported CSV files have a decimal comma (and a semicolon between the values), as an Excel set
    /// to German reads them.
    pub comma: bool,
}

impl Units {
    /// The factor a value in `unit` is shown multiplied by, and the unit shown; `None` where the choice leaves it.
    pub fn of(self, unit: &str) -> Option<(f64, String)> {
        let rpm = 60.0 / std::f64::consts::TAU;
        match unit {
            "rad/s" if self.rpm => Some((rpm, "rpm".into())),
            "m" | "m/s" | "m/s²" if self.mm => Some((1e3, format!("m{unit}"))),
            _ => None,
        }
    }

    /// `of`, or the value as it is.
    pub fn scale(self, unit: &str) -> (f64, String) {
        self.of(unit).unwrap_or((1.0, unit.to_string()))
    }
}

/// The travelled path's points up to `time` (all of them for `None`, live): what the 3D view draws while the timeline
/// shows an older scene. The points are in time order.
pub fn trail_until(points: &[crate::session::TrailPoint], time: Option<f64>) -> &[crate::session::TrailPoint] {
    match time {
        Some(time) => &points[..points.partition_point(|p| p.time <= time)],
        None => points,
    }
}

/// A torque-speed chart with its speeds times `factor` (`Units`), its torques as they are.
pub fn scaled_speeds(chart: &TorqueSpeed, factor: f64) -> TorqueSpeed {
    let scale =
        |lines: &[Vec<[f64; 2]>; 2]| lines.clone().map(|line| line.into_iter().map(|[w, t]| [w * factor, t]).collect());
    TorqueSpeed { peak: scale(&chart.peak), s1: scale(&chart.s1), voltage: scale(&chart.voltage), ..chart.clone() }
}

#[cfg(test)]
mod tests {
    /// A signed torque goes through zero midway. A later missing
    /// value cannot invalidate the exact sample just before it.
    #[test]
    fn scene_overlays_use_displayed_time_even_on_rewind() {
        let mut history = super::History::new(4);
        for row in [[0., -4.], [1., 4.], [2., f64::NAN], [3., 8.]] {
            history.push(&row);
        }
        for t in [-1., 1.5, 2., 4., f64::NAN] {
            assert_eq!(history.value_at(t, 1), None);
        }
        for (t, v) in [(1., 4.), (0.5, 0.), (0.25, -2.), (0., -4.)] {
            assert_eq!(history.value_at(t, 1), Some(v));
        }
    }

    /// t=102 is a gap and 103 falls between the bucket extrema.
    #[test]
    fn zoom_reads_raw_samples_at_their_exact_times() {
        let calls = std::cell::Cell::new(0);
        let sample = |i: usize| {
            calls.set(calls.get() + 1);
            [i as f64, if i == 102 { f64::NAN } else { (i % 10) as f64 }]
        };
        let first = |t: f64| t.ceil() as usize;
        let trace = super::Trace::detail(60000, [101., 104.], first, sample).unwrap();
        assert_eq!(
            trace.segments().collect::<Vec<_>>(),
            [&[[100., 0.], [101., 1.]][..], &[[103., 3.], [104., 4.], [105., 5.]][..]]
        );
        assert_eq!(calls.get(), 6);
        assert!(super::Trace::detail(60000, [0., 59999.], first, sample).is_none());
    }
    use super::*;

    /// Followed frame by frame, a trace is what it is worked out from the whole window at once, with samples that are no
    /// number too, and it has the window's extremes: over a window that fills, passes the sizes of its stretches and
    /// moves on, and over one cut short.
    #[test]
    fn a_trace_followed_is_the_trace_worked_out_anew() {
        let mut rows = History::new(40_000);
        let mut followed = Thinned::default();
        let mut sizes = std::collections::BTreeSet::new();
        for k in 0..60_000u64 {
            let t = k as f64 * 1e-3;
            let value = if k % 977 == 5 { f64::NAN } else { (t * 9.0).sin() * (1.0 + (k * 7919 % 1009) as f64 * 1e-3) };
            rows.push(&[t, value]);
            if k % 797 != 0 {
                continue;
            }
            let from = rows.first_at(t - if k < 50_000 { 30.0 } else { 7.0 });
            let trace = followed.trace(&rows, 1, from);
            let anew = Thinned::default().trace(&rows, 1, from);
            let bits = |t: &Trace| t.points.iter().map(|p| p.map(f64::to_bits)).collect::<Vec<_>>();
            assert_eq!(bits(&trace), bits(&anew), "at {t} s");
            assert!(trace.points.len() <= 2 * PLOT_BUCKETS + 4 && trace.points.is_sorted_by(|a, b| a[0] < b[0]));
            let values = || rows.iter().skip(from).map(|row| row[1]);
            let (min, max) = (values().fold(f64::INFINITY, f64::min), values().fold(f64::NEG_INFINITY, f64::max));
            let drawn = |pick: fn(f64, f64) -> f64, start| trace.points.iter().fold(start, |m, p| pick(m, p[1]));
            assert_eq!((drawn(f64::min, f64::INFINITY), drawn(f64::max, f64::NEG_INFINITY)), (min, max));
            let stats = trace.stats.unwrap();
            assert_eq!((stats.min, stats.max), (min, max));
            let finite = || values().filter(|v| v.is_finite());
            let rms = (finite().map(|v| v * v).sum::<f64>() / finite().count() as f64).sqrt();
            assert!((stats.rms - rms).abs() < 1e-12);
            for segment in trace.segments() {
                let block = |t: f64| ((t * 1000.0).round() as u64 + 971) / 977;
                assert_eq!(block(segment[0][0]), block(segment.last().unwrap()[0]));
                assert!(segment.iter().all(|p| p[1].is_finite()));
            }
            sizes.insert(followed.every);
        }
        assert_eq!(sizes.into_iter().collect::<Vec<_>>(), [1, 4, 8, 16]);
    }

    /// A copy keeps the samples it was made of while the history goes on, and shares them until then.
    #[test]
    fn a_copy_of_the_history_stays_as_it_was() {
        let mut rows = History::new(3000);
        (0..5000).for_each(|k| rows.push(&[k as f64, 1.0]));
        let kept = rows.last_seconds(999.0);
        (5000..9000).for_each(|k| rows.push(&[k as f64, 2.0]));
        assert_eq!((kept.len(), kept.get(0), kept.back()), (1000, Some(&[4000.0, 1.0][..]), Some(&[4999.0, 1.0][..])));
        assert_eq!((rows.len(), rows.get(0)), (3000, Some(&[6000.0, 2.0][..])));
    }

    /// A belt axis stands 0.9 mm behind its setpoint at the tool while its encoder-side following error is 0.1 mm:
    /// the tool error is setpoint minus position, 1.0000 - 0.9991 = 0.9 mm, not the 0.1 mm; without setpoint signals
    /// it is the following error, and says so.
    #[test]
    fn the_tool_error_is_setpoint_minus_position_not_the_motor_side_error() {
        let run = |ids: &[&str], row: &[f64]| {
            let signals = ids.iter().map(|id| SignalInfo::new(*id, "owner", "quantity", "m")).collect();
            Run::from_rows("run".into(), RunKind::Live, "m", signals, &[], [row])
        };
        let tool = Channel { quantity: Quantity::ToolError, motor: 0 };
        let full = run(
            &["time", "axis.x.position", "axis.x.position_setpoint", "axis.x.following_error"],
            &[0.0, 0.9991, 1.0, 0.0001],
        );
        assert!((full.channel(tool).unwrap()[0] - 0.0009).abs() < 1e-12 && !full.tool_error_is_motor_side());
        let bare = run(&["time", "axis.x.following_error"], &[0.0, 0.0001]);
        assert!((bare.channel(tool).unwrap()[0] - 0.0001).abs() < 1e-12 && bare.tool_error_is_motor_side());
    }
}
