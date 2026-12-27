//! Drive traces: what a drive's scope exports, read from CSV and replayed through the simulator.

use crate::control::Command;
use crate::sim::Sim;
use sim_core::{Config, ConfigError, MachineEntry, MotorInfo};

/// A trace that cannot be read or replayed; `key` is a translation key, `detail` its argument.
#[derive(Debug, Clone, PartialEq)]
pub struct TraceError {
    pub key: &'static str,
    pub detail: String,
}

impl From<ConfigError> for TraceError {
    fn from(e: ConfigError) -> Self {
        Self { key: e.key(), detail: e.detail().into() }
    }
}

/// Whether the motors turn by the same angle per travel of each axis everywhere: at 40 % and at 60 % of every range,
/// 1 mm along each axis, to 1e-9. The fit per axis (`identify::fit_rigid`) takes the motor angles per axis travel as
/// constant, so it refuses a machine whose transformation is not linear (the delta's arms, a SCARA), which gave numbers
/// without meaning; those are fitted in the motors' own coordinates (`identify::fit_joints`). Replay works for both.
pub fn linear_transformation(machine: &dyn sim_core::Machine) -> bool {
    let (axes, motors) = (machine.axes(), machine.motors().len());
    let turned = |pose: &[f64], axis: usize| {
        let (mut a, mut b) = (vec![0.0; motors], vec![0.0; motors]);
        let ahead: Vec<f64> = pose.iter().enumerate().map(|(i, p)| if i == axis { p + 1e-3 } else { *p }).collect();
        machine.inverse(pose, &mut a);
        machine.inverse(&ahead, &mut b);
        b.iter().zip(&a).map(|(b, a)| b - a).collect::<Vec<f64>>()
    };
    let at = |share: f64| axes.iter().map(|a| a.min + share * (a.max - a.min)).collect::<Vec<f64>>();
    (0..axes.len()).all(|axis| {
        turned(&at(0.4), axis)
            .iter()
            .zip(turned(&at(0.6), axis))
            .all(|(a, b)| (a - b).abs() <= 1e-9 * a.abs().max(1e-6))
    })
}

/// Whether the fit per axis (`identify::fit_rigid`) applies: a linear transformation, and a rigid model whose torques
/// per unit of each axis's acceleration are the same at 10 %, 20 % ... 90 % of every range (a SCARA's inertia, even in its
/// elbow angle, agrees at poses symmetric about the middle; a cam's dwells hold two probes alike), to `PER_AXIS_SPREAD` of
/// the largest. A SCARA's tool pose is its joints, linear, but the inertia an arm turns changes with the pose.
pub fn per_axis_fit(machine: &dyn sim_core::Machine) -> bool {
    let (axes, motors) = (machine.axes(), machine.motors().len());
    let at = |share: f64| axes.iter().map(|a| a.min + share * (a.max - a.min)).collect::<Vec<f64>>();
    let inertia = |pose: &[f64], axis: usize| {
        let (mut a, mut b) = (vec![0.0; motors], vec![0.0; motors]);
        let acc: Vec<f64> = (0..axes.len()).map(|i| if i == axis { 1.0 } else { 0.0 }).collect();
        machine.feedforward_torque(pose, &vec![0.0; axes.len()], &mut a);
        machine.feedforward_torque(pose, &acc, &mut b);
        b.iter().zip(&a).map(|(b, a)| b - a).collect::<Vec<f64>>()
    };
    // Nine poses across the range, 10 % to 90 %: two of them can both fall in a dwell of a cam (the Geneva drive's and the
    // indexer's reflected inertia varies 5 to 7 times, yet agreed at 35 % and 60 %).
    let same = |axis: usize| {
        let low = inertia(&at(0.1), axis);
        let largest = low.iter().fold(0.0, |m: f64, v| m.max(v.abs()));
        (2..=9).all(|k| {
            let high = inertia(&at(k as f64 / 10.0), axis);
            low.iter().zip(&high).all(|(a, b)| (a - b).abs() <= PER_AXIS_SPREAD * largest)
        })
    };
    linear_transformation(machine) && (0..axes.len()).all(same)
}

/// How far the torques per unit of an axis's acceleration may differ across the range for the fit per axis
/// (`per_axis_fit`), of the largest: the fitted mass is then their mean over the trace, and how far the inertia strays
/// from it over the trace's poses is in the mass's error (`AxisFit::mass_spread`), so this only chooses which of the two
/// fits answers, and both answer honestly on either side of it (the disc cam per axis without its payload and in its
/// motor's coordinates with it, `a_mass_that_varies_over_the_poses_carries_its_spread_in_its_error`). The T-shaped belt gantry's belt (its runs on the vertical posts and its share in the
/// Z axis's moves) changes its torques by up to 3.9 % over the range (4.5 % without the payload); the other machines
/// fitted per axis by 0; the disc cam by 6.2 % (4.1 % without the payload, so its config without one is fitted per
/// axis); the slider-crank, the SCARA, the indexers' cams and the arm by 40 % and more.
pub const PER_AXIS_SPREAD: f64 = 0.05;

/// One motor's columns of a trace, all at the motor shaft: position setpoint, position, speed, torque.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MotorTrace {
    pub setpoint: Vec<f64>,
    pub angle: Vec<f64>,
    pub speed: Vec<f64>,
    pub torque: Vec<f64>,
}

impl MotorTrace {
    pub fn following_error(&self) -> Vec<f64> {
        self.setpoint.iter().zip(&self.angle).map(|(s, a)| s - a).collect()
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Trace {
    pub time: Vec<f64>,
    pub motors: Vec<MotorTrace>,
    /// Per axis the tool's speed and acceleration setpoints row by row, where the trace carries them (a file written by
    /// a run: `axis.<id>.velocity_setpoint`, `.acceleration_setpoint`); empty for a drive's trace, whose rates `replay`
    /// derives from the rows.
    pub tool_rates: Vec<[Vec<f64>; 2]>,
    /// Per motor the load's position as the motor angle it stands for without play, twist and transmission error (a
    /// scale at the load, through the rigid kinematics); empty where the trace has none (`load_offsets`).
    pub loads: Vec<Vec<f64>>,
}

/// A table with semicolons between its cells and a decimal comma in them, as a German Excel writes it, with commas and
/// points; any other as it is.
fn with_points(text: &str) -> std::borrow::Cow<'_, str> {
    if text.lines().find(|l| !l.trim().is_empty()).is_some_and(|head| head.contains(';')) {
        text.replace(',', ".").replace(';', ",").into()
    } else {
        text.into()
    }
}

/// The named columns of a CSV table with a header line. A unit in brackets after a column's name is
/// dropped; columns that are not asked for are ignored.
pub fn columns(text: &str, names: &[String]) -> Result<Vec<Vec<f64>>, TraceError> {
    let text = with_points(text);
    let mut lines = text.lines().filter(|l| !l.trim().is_empty());
    let header: Vec<&str> =
        lines.next().unwrap_or("").split(',').map(|h| h.split('[').next().unwrap_or("").trim()).collect();
    let mut at = Vec::new();
    for name in names {
        at.push(
            header
                .iter()
                .position(|h| h == name)
                .ok_or_else(|| TraceError { key: "error-trace-column", detail: name.clone() })?,
        );
    }
    let mut out = vec![Vec::new(); names.len()];
    for line in lines {
        let fields: Vec<&str> = line.split(',').collect();
        for (column, &i) in out.iter_mut().zip(&at) {
            let value = fields.get(i).and_then(|f| f.trim().parse::<f64>().ok()).filter(|v| v.is_finite());
            column.push(value.ok_or_else(|| TraceError { key: "error-trace-row", detail: line.into() })?);
        }
    }
    Ok(out)
}

/// Refuses times that do not rise, naming the first data row (1 = the row under the header) that does not.
pub fn rising(time: &[f64]) -> Result<(), TraceError> {
    if let Some(i) = time.iter().position(|t| !t.is_finite()) {
        return Err(TraceError { key: "error-import-time", detail: format!("row {}: {} s", i + 1, time[i]) });
    }
    match time.windows(2).position(|p| !(p[1] > p[0])) {
        Some(i) => Err(TraceError {
            key: "error-import-time",
            detail: format!("row {}: {} s after {} s", i + 2, time[i + 1], time[i]),
        }),
        None => Ok(()),
    }
}

impl Trace {
    /// Public callers can construct a trace without going through the CSV reader.
    pub(crate) fn validate(&self, motors: usize) -> Result<(), TraceError> {
        rising(&self.time)?;
        let fits = |v: &Vec<f64>| v.len() == self.time.len() && v.iter().all(|x| x.is_finite());
        if self.motors.len() != motors
            || self.motors.iter().any(|m| ![&m.setpoint, &m.angle, &m.speed, &m.torque].into_iter().all(fits))
            || self.tool_rates.iter().flatten().any(|v| !v.is_empty() && !fits(v))
        {
            return Err(TraceError { key: "error-trace-shape", detail: String::new() });
        }
        Ok(())
    }

    /// Reads a trace whose columns are named like the simulator's signals: `time` and per motor
    /// `motor.<id>.angle_setpoint`, `.angle`, `.speed` and `.torque`. So a file written by a run is a trace.
    pub fn parse(text: &str, motors: &[MotorInfo]) -> Result<Self, TraceError> {
        let mut names = vec!["time".to_string()];
        for motor in motors {
            names.extend(["angle_setpoint", "angle", "speed", "torque"].map(|n| format!("motor.{}.{n}", motor.id)));
        }
        let mut found = columns(text, &names)?.into_iter();
        let time = found.next().unwrap_or_default();
        rising(&time)?;
        let mut next = || found.next().unwrap_or_default();
        let motors = motors
            .iter()
            .map(|_| MotorTrace { setpoint: next(), angle: next(), speed: next(), torque: next() })
            .collect();
        // The axes' speed and acceleration setpoints, where every axis named in the header has both.
        let text = &with_points(text);
        let header: Vec<&str> = text
            .lines()
            .find(|l| !l.trim().is_empty())
            .unwrap_or("")
            .split(',')
            .map(|h| h.split('[').next().unwrap_or("").trim())
            .collect();
        let axes: Vec<&str> =
            header.iter().filter_map(|h| h.strip_prefix("axis.")?.strip_suffix(".position")).collect();
        let names: Vec<String> = axes
            .iter()
            .flat_map(|a| ["velocity_setpoint", "acceleration_setpoint"].map(|n| format!("axis.{a}.{n}")))
            .collect();
        let tool_rates = match columns(text, &names) {
            Ok(found) if !axes.is_empty() => found.chunks(2).map(|c| [c[0].clone(), c[1].clone()]).collect(),
            _ => Vec::new(),
        };
        Ok(Self { time, motors, tool_rates, loads: Vec::new() })
    }

    /// Adds the present state of a simulation as one row, with the values a run writes to CSV.
    pub fn record(&mut self, sim: &Sim) {
        let n = sim.control.drives.len();
        let (mut angle, mut speed) = (vec![0.0; n], vec![0.0; n]);
        sim.machine.motor_state(&sim.state, &mut angle, &mut speed);
        self.motors.resize(n, MotorTrace::default());
        self.loads.resize(n, Vec::new());
        let axes = sim.machine.axes().len();
        let (mut tool, mut rate, mut load) = (vec![0.0; axes], vec![0.0; axes], vec![0.0; n]);
        sim.machine.scale_state(&sim.state, &mut tool, &mut rate);
        sim.machine.inverse(&tool, &mut load);
        self.loads.iter_mut().zip(load).for_each(|(column, at)| column.push(at));
        self.time.push(sim.time());
        for (k, motor) in self.motors.iter_mut().enumerate() {
            let drive = &sim.control.drives[k];
            motor.setpoint.push(drive.pos_set);
            motor.angle.push(angle[k]);
            motor.speed.push(speed[k]);
            motor.torque.push(drive.torque);
        }
    }
}

/// The shortest run-up of a replay (`replay`), s: long enough for the loops' integrators and the friction to settle
/// at the trace's first speed before its first row.
pub const RUN_UP_S: f64 = 0.25;

/// The longest a position setpoint may stand from one controller cycle to the next and still be read as one cycle's
/// (`setpoint_cycle`), s: beyond it, setpoints that stand and step are the motion itself.
const LONGEST_CYCLE_S: f64 = 0.01;

/// How many rows each position setpoint of the trace stands for, and the first row (modulo that) with a new one: a
/// trace recorded faster than its controller's cycle holds a staircase, whose changes all lie whole cycles apart. (1, 0)
/// for a row per cycle.
fn setpoint_cycle(trace: &Trace) -> (usize, usize) {
    let new = |i: &usize| trace.motors.iter().any(|m| m.setpoint[*i] != m.setpoint[*i - 1]);
    let changes: Vec<usize> = (1..trace.time.len()).filter(new).collect();
    let gcd = |mut a: usize, mut b: usize| {
        while b > 0 {
            (a, b) = (b, a % b);
        }
        a
    };
    let cycle = changes.windows(2).fold(0, |all, w| gcd(all, w[1] - w[0]));
    // Behind the start, `replay` needs three rows.
    if cycle < 2 || trace.time.len() < 4 * cycle || trace.time[cycle] - trace.time[0] > LONGEST_CYCLE_S {
        return (1, 0);
    }
    (cycle, changes[0] % cycle)
}

/// Plays the position setpoints of a trace through the simulator and returns what the simulated drives
/// did at the times of the trace's rows. The replay starts from the trace's own state, whatever the config's start pose:
/// at rest at a pose before it, it runs up to the first row's position setpoint at the first row's measured speed, so a
/// recording cut out of a longer motion replays without the jolt of a start from rest. The run-up is a smootherstep of
/// the speed (rest to that speed, zero acceleration at both ends, `RUN_UP_S` or more, so that its acceleration stays
/// within a quarter of each axis's limit), the way covered half the speed times its time; the pose it starts at has to
/// be within the axes' ranges; the run-up starts where the machine's setpoint stands at rest there (its motors, a sag
/// away from the tool) and takes that difference up on the way. A trace that starts at rest where the config's own
/// machine stands at rest (a trace written by a run of the config) is replayed from that state with no run-up, the
/// first row the machine at rest, as before the run-up existed: it replays onto itself to rounding.
///
/// The setpoints become tool poses (the machine's forward transformation) and run with their speeds and accelerations
/// as `Command::RatedTrajectory`, so the simulator's own controller makes the speed and torque feedforward from them, as
/// it does for any path. With a row per profile cycle, or several, the position setpoints are reproduced exactly: of rows that
/// hold the same setpoint until the controller's next cycle, the first stands for them all (`setpoint_cycle`; taken as
/// they are, the rows are a staircase whose slopes threw axes against their stops until 25 December 2026). Where the trace
/// carries the tool's speed and acceleration setpoints (`Trace::tool_rates`, a file written by a run), those are the
/// rates; a drive's trace has none, and they are derived from the rows (`slopes`: the quartic through the five rows
/// around each that do not straddle a step of the jerk), which gives a planned motion's own. Slopes between rows were
/// off by up to jerk x row, which moved what the fit finds on a run's own trace by up to 0.63 % (11 of its standard
/// errors on the six-strut platform). Behind the last row the motion carries on (below): the trace's end is not forced to rest.
pub fn replay(entry: &MachineEntry, cfg: &Config, trace: &Trace) -> Result<Trace, TraceError> {
    // The rows are a stream, interpolated between neighbours as a drive does (the Hermite cubic, whatever the config's
    // `profile.trajectory_spline`): the C2 spline, clamped at rest at the end of the run-out below, rang back over
    // the rows before it, the last ones off by 4 N m of torque on a belt axis and 800 N m on a linear motor.
    let mut cfg = cfg.clone();
    cfg.set_text("profile.trajectory_spline = \"hermite\"")?;
    // The rows are the drives' setpoints, behind the input shaper and the fieldbus: neither acts on them a second time.
    let delayed = cfg.bool("effects.fieldbus_delay")?;
    for effect in ["input_shaping", "fieldbus_delay", "fieldbus_jitter"] {
        cfg.set_text(&format!("effects.{effect} = false"))?;
    }
    let rows = trace.time.len();
    // The first row is the start, and carrying on behind the last one (below) takes three more.
    if rows < 4 {
        return Err(TraceError { key: "error-trace-short", detail: String::new() });
    }
    let machine = (entry.build)(&crate::catalog::resolve(entry, &cfg)?)?;
    trace.validate(machine.motors().len())?;
    let pose_of = |angles: &[f64]| {
        let mut pose = vec![0.0; machine.axes().len()];
        machine.forward(angles, &mut pose);
        pose
    };
    // The trace's state at its first row: the position setpoint's pose, and the measured speed in tool units (the pose
    // 1 ms ahead at that speed).
    let first: Vec<f64> = trace.motors.iter().map(|m| m.setpoint[0]).collect();
    let mut start = pose_of(&first);
    let ahead = pose_of(&trace.motors.iter().map(|m| m.setpoint[0] + 1e-3 * m.speed[0]).collect::<Vec<f64>>());
    let speed: Vec<f64> = ahead.iter().zip(&start).map(|(a, s)| (a - s) / 1e-3).collect();
    let step = trace.time[1] - trace.time[0];
    // The first row's setpoint may be some rows old: the motion has gone on since.
    let (cycle, phase) = setpoint_cycle(trace);
    let age = ((cycle - phase) % cycle) as f64 * step;
    start.iter_mut().zip(&speed).for_each(|(p, v)| *p += v * age);
    // A trace that starts at rest where the config's own machine stands at rest (its drives' setpoints those of the
    // first row: a trace written by a run of this config) is replayed from that very state, with no run-up: so it
    // replays onto itself to rounding, where the gear mesh sticks at rest too (an arm, a machine on cables).
    let at_rest = trace.motors.iter().all(|m| m.speed[0].abs() <= 1e-9);
    let own = Sim::new(entry, &cfg)?;
    // A drive writes its setpoint in whole encoder counts: one count off is the same place. Started elsewhere, the machine
    // would stand on the other flank of its backlash once the run-up has taken the difference up.
    let count = std::f64::consts::TAU / cfg.positive("drive.encoder_counts_per_rev")?;
    let same_start = own.control.drives.iter().zip(&first).all(|(d, s)| (d.pos_set - s).abs() <= count);
    // Peak acceleration of the smootherstep: 15/8 of speed over time.
    let long =
        machine.axes().iter().zip(&speed).map(|(a, v)| 1.875 * v.abs() / (0.25 * a.max_acc)).fold(RUN_UP_S, f64::max);
    let run_up = if at_rest && same_start { 0 } else { (long / step).ceil() as usize + 1 };
    let span = run_up.saturating_sub(1) as f64 * step;
    let from: Vec<f64> = start.iter().zip(&speed).map(|(p, v)| p - 0.5 * v * span).collect();
    let mut sim = if run_up == 0 {
        own
    } else {
        cfg.set("start.pose", toml::Value::Array(from.iter().map(|p| toml::Value::Float(*p)).collect()))?;
        Sim::new(entry, &cfg)?
    };
    // The setpoint of a machine at rest is where its motors stand, some hundredths of a millimetre from the tool where
    // gravity twists its gears or stretches its belts or cables (`Controller::command`): the run-up starts there and
    // takes the difference up along a smoothstep, so the setpoint does not step.
    let rest = sim.control.planned_pos().to_vec();
    // Smootherstep of the speed, integrated: s(u) = 2.5 u^4 - 3 u^5 + u^6, 1/2 at u = 1; with its speed and acceleration
    // (`rates`, for a trace that carries its own).
    let (mut points, mut rates): (Vec<(f64, Vec<f64>)>, Vec<[Vec<f64>; 2]>) = (0..run_up)
        .map(|k| {
            let u = k as f64 / (run_up - 1) as f64;
            let way = [
                span * (2.5 * u.powi(4) - 3.0 * u.powi(5) + u.powi(6)),
                10.0 * u.powi(3) - 15.0 * u.powi(4) + 6.0 * u.powi(5),
                (30.0 * u * u - 60.0 * u.powi(3) + 30.0 * u.powi(4)) / span,
            ];
            let blend = [
                1.0 - u * u * u * (10.0 - 15.0 * u + 6.0 * u * u),
                -(30.0 * u * u - 60.0 * u.powi(3) + 30.0 * u.powi(4)) / span,
                -(60.0 * u - 180.0 * u * u + 120.0 * u.powi(3)) / (span * span),
            ];
            let at = |d: usize| (0..from.len()).map(|i| speed[i] * way[d] + (rest[i] - from[i]) * blend[d]).collect();
            let pose: Vec<f64> =
                (0..from.len()).map(|i| from[i] + speed[i] * way[0] + (rest[i] - from[i]) * blend[0]).collect();
            ((k as f64 * step, pose), [at(1), at(2)])
        })
        .unzip();
    // A row holds the setpoint the drive worked with up to the row's time (a run writes a row before it
    // computes the step at that time). So each row is commanded one row earlier: the first row, the start, ends the
    // run-up, and row i follows at the run-up's end plus the time from row 1 to row i + 1. Without a run-up, row 1 is
    // commanded at once and row 0 is the machine at rest.
    let offset = if run_up == 0 { 0.0 } else { span + step };
    // The rate columns are the controller's: behind a fieldbus's delay the drives' positions come later.
    let rated =
        !delayed && trace.tool_rates.len() == from.len() && trace.tool_rates.iter().flatten().all(|v| v.len() == rows);
    // A run's own file played from its start meets the held rows at its own ticks only, with their rates: as it is.
    let kept = |i: &usize| i % cycle == phase || (run_up == 0 && (rated || *i == 1));
    points.extend((1..rows).filter(kept).map(|i| {
        let setpoint: Vec<f64> = trace.motors.iter().map(|m| m.setpoint[i]).collect();
        (offset + trace.time[i] - trace.time[1], pose_of(&setpoint))
    }));
    let rate = |d: usize, i: usize| trace.tool_rates.iter().map(|r| r[d][i]).collect::<Vec<f64>>();
    rates.extend((1..rows).filter(kept).map(|i| if rated { [rate(0, i), rate(1, i)] } else { Default::default() }));
    // A trajectory ends at rest, a trace may end in motion. Two more points, carrying on with the last
    // rows' speed and acceleration, put the stop and the piece of curve that bends towards it behind
    // the last row.
    for _ in 0..2 {
        let [a, b, c] = [1, 2, 3].map(|back| &points[points.len() - back]);
        let (time, gap) = (2.0 * a.0 - b.0, a.0 - b.0);
        points.push((time, (0..a.1.len()).map(|i| 3.0 * a.1[i] - 3.0 * b.1[i] + c.1[i]).collect()));
        let [v, acc] = rates[rates.len() - 1].clone();
        rates.push([v.iter().zip(&acc).map(|(v, a)| v + a * gap).collect(), acc]);
    }
    // A drive's trace has no rate columns: its rows' speeds and accelerations come from the rows around them (`slopes`),
    // so it runs as a run's trace does, a quintic through them, not a cubic whose acceleration steps at every row.
    if !rated {
        for k in run_up..points.len() {
            rates[k] = slopes(&points, k);
        }
    }
    let (speeds, accelerations) = rates.into_iter().map(|[v, a]| (v, a)).unzip();
    let command = Command::RatedTrajectory(points, speeds, accelerations);
    sim.command(command).map_err(|e| TraceError { key: e.key, detail: String::new() })?;
    let mut out = Trace::default();
    for time in &trace.time {
        while sim.step < ((time - trace.time[0] + offset) / sim.dt).round() as u64 {
            sim.step();
        }
        sim.check().map_err(|e| TraceError { key: e.key(), detail: e.detail().into() })?;
        out.record(&sim);
    }
    out.time.clone_from(&trace.time);
    Ok(out)
}

/// Speed and acceleration at point `k` of a curve given by its points (at least five), per axis from the quartic through
/// five neighbouring points that hold `k`: of the five such windows the most central one whose fourth divided difference
/// is within `SMOOTHEST` of the smallest. A planned motion is a piecewise cubic in time (the jerk steps), so a window
/// that does not straddle a step gives the plan's own speed and acceleration, where the central one, straddling it, was
/// off by about jerk step x row interval in the acceleration and moved a fit by 5 of its standard errors. Where the rows
/// carry noise (setpoints in encoder counts) the windows' differences are all of its size, and the central window,
/// which amplifies it least (a fifth of what a window at the end does), is kept: always taking the smallest put the
/// synthetic belt axis's replay at 0.00397 N m RMS, 0.00348 with the cubic before, 0.00311 now (datasets/RESULTS.md; 0.00307 on the trace regenerated on 17 November 2026).
fn slopes(points: &[(f64, Vec<f64>)], k: usize) -> [Vec<f64>; 2] {
    /// How much smoother than the central window another has to be to be taken.
    const SMOOTHEST: f64 = 10.0;
    let n = points.len();
    let t = |i: usize| points[i].0;
    let starts = || {
        let mut s: Vec<usize> = (k.saturating_sub(4)..=k.min(n - 5)).collect();
        s.sort_by_key(|&s| (2 * s + 4).abs_diff(2 * k));
        s
    };
    let axes = points[k].1.len();
    let (mut speed, mut acc) = (vec![0.0; axes], vec![0.0; axes]);
    for a in 0..axes {
        let fourth = |s: usize| {
            (s..s + 5)
                .map(|j| points[j].1[a] / (s..s + 5).filter(|&i| i != j).map(|i| t(j) - t(i)).product::<f64>())
                .sum::<f64>()
                .abs()
        };
        let smallest = starts().into_iter().map(fourth).fold(f64::INFINITY, f64::min);
        let s = starts().into_iter().find(|&s| fourth(s) <= SMOOTHEST * smallest).unwrap_or(0);
        let times: Vec<f64> = (s..s + 5).map(t).collect();
        let w = fornberg(t(k), &times);
        speed[a] = (0..5).map(|j| w[j][1] * points[s + j].1[a]).sum();
        acc[a] = (0..5).map(|j| w[j][2] * points[s + j].1[a]).sum();
    }
    [speed, acc]
}

/// Weights of the values at `x` for the value, first and second derivative at `z` of the polynomial through them
/// (Fornberg 1988, Math. Comp. 51, 699): `w[j][m]`.
fn fornberg(z: f64, x: &[f64]) -> Vec<[f64; 3]> {
    let mut c = vec![[0.0; 3]; x.len()];
    c[0][0] = 1.0;
    let (mut c1, mut c4) = (1.0, x[0] - z);
    for i in 1..x.len() {
        let (mut c2, c5) = (1.0, c4);
        c4 = x[i] - z;
        for j in 0..i {
            let c3 = x[i] - x[j];
            c2 *= c3;
            if j == i - 1 {
                for m in (1..3).rev() {
                    c[i][m] = c1 * (m as f64 * c[i - 1][m - 1] - c5 * c[i - 1][m]) / c2;
                }
                c[i][0] = -c1 * c5 * c[i - 1][0] / c2;
            }
            for m in (1..3).rev() {
                c[j][m] = (c4 * c[j][m] - m as f64 * c[j][m - 1]) / c3;
            }
            c[j][0] = c4 * c[j][0] / c3;
        }
        c1 = c2;
    }
    c
}

/// A timestamp in the first recording and its enclosing samples in the second.
#[derive(Clone, Copy, Debug)]
pub struct TimeMatch {
    pub row: usize,
    left: usize,
    right: usize,
    weight: f64,
}

impl TimeMatch {
    pub fn value(self, at: impl Fn(usize) -> f64) -> f64 {
        let a = at(self.left);
        if self.left == self.right { a } else { a + self.weight * (at(self.right) - a) }
    }
}

/// Linear interpolation on the first clock, strictly within the intersection.
/// Validate both clocks before emitting the first pair. Never use a
/// neighbouring sample for an exact match (that neighbour may be missing).
pub fn time_matches(
    a: impl Iterator<Item = f64> + Clone,
    b: impl Iterator<Item = f64> + Clone,
) -> impl Iterator<Item = TimeMatch> {
    fn valid(mut clock: impl Iterator<Item = f64>) -> bool {
        let mut previous = f64::NEG_INFINITY;
        clock.all(|t| {
            let ok = t.is_finite() && t > previous;
            previous = t;
            ok
        })
    }
    let valid = valid(a.clone()) && valid(b.clone());
    let a = a.take(if valid { usize::MAX } else { 0 });
    let mut b = b.enumerate().peekable();
    let mut previous = None;
    a.enumerate().filter_map(move |(row, t)| {
        while b.peek().is_some_and(|&(_, time)| time < t) {
            previous = b.next();
        }
        let &(right, end) = b.peek()?;
        if end == t {
            return Some(TimeMatch { row, left: right, right, weight: 0.0 });
        }
        let (left, start) = previous?;
        (start < t && t < end).then(|| TimeMatch { row, left, right, weight: (t - start) / (end - start) })
    })
}

fn sample(column: &[f64], i: usize) -> f64 {
    column.get(i).copied().unwrap_or(f64::NAN)
}

/// Column names and tolerance keys in the coordinates of the actual motor.
pub fn residual_names(linear: bool) -> [&'static str; 4] {
    if linear {
        ["force_rms_n", "force_peak_n", "following_error_rms_m", "following_error_peak_m"]
    } else {
        ["torque_rms_nm", "torque_peak_nm", "following_error_rms_rad", "following_error_peak_rad"]
    }
}

/// Per motor the torque and following error residuals (RMS and absolute peak)
/// at the measured timestamps covered by the replay.
pub fn differences(measured: &Trace, simulated: &Trace) -> Vec<[f64; 4]> {
    let apart = |a: &[f64], b: &[f64]| {
        let matches = time_matches(measured.time.iter().copied(), simulated.time.iter().copied());
        residual_stats(matches.map(|m| sample(a, m.row) - m.value(|i| sample(b, i))))
    };
    measured
        .motors
        .iter()
        .zip(&simulated.motors)
        .map(|(m, s)| {
            let torque = apart(&m.torque, &s.torque);
            let error = apart(&m.following_error(), &s.following_error());
            [torque.0, torque.1, error.0, error.1]
        })
        .collect()
}

/// The differences at the measured timestamps the replay covers, a channel each: every motor's torque, and where both
/// traces have a load position, how far it stands ahead of its motor, without its mean (`load_offsets`).
pub(crate) fn residuals(measured: &Trace, simulated: &Trace) -> Vec<Vec<f64>> {
    let apart = |a: &[f64], b: &[f64]| -> Vec<f64> {
        time_matches(measured.time.iter().copied(), simulated.time.iter().copied())
            .map(|m| sample(a, m.row) - m.value(|i| sample(b, i)))
            .collect()
    };
    let motors = || measured.motors.iter().zip(&simulated.motors);
    let mut out: Vec<Vec<f64>> = motors().map(|(m, s)| apart(&m.torque, &s.torque)).collect();
    for (k, (m, s)) in motors().enumerate() {
        let ahead = |t: &Trace, motor: &[f64]| -> Option<Vec<f64>> {
            let load = t.loads.get(k).filter(|load| load.len() == motor.len())?;
            Some(load.iter().zip(motor).map(|(l, m)| l - m).collect())
        };
        if let (Some(a), Some(b)) = (ahead(measured, &m.angle), ahead(simulated, &s.angle)) {
            let mut r = apart(&a, &b);
            let mean = r.iter().sum::<f64>() / r.len() as f64;
            r.iter_mut().for_each(|v| *v -= mean);
            out.push(r);
        }
    }
    out
}

/// Per motor with a load position in both traces, the load ahead of its motor (load less motor angle, rad: the play, the
/// twist and the transmission error between them), measured against simulated at the measured timestamps: the RMS and the
/// worst difference and the measured offset's span. The mean of each offset is taken off first: where the two scales
/// have their zero is a matter of homing. None for a motor without.
pub fn load_offsets(measured: &Trace, simulated: &Trace) -> Vec<Option<[f64; 3]>> {
    let offset = |t: &Trace, k: usize| -> Option<Vec<f64>> {
        let (load, motor) = (t.loads.get(k)?, &t.motors[k].angle);
        (load.len() == motor.len()).then(|| load.iter().zip(motor).map(|(l, m)| l - m).collect())
    };
    (0..measured.motors.len().min(simulated.motors.len()))
        .map(|k| {
            let (m, s) = (offset(measured, k)?, offset(simulated, k)?);
            let pairs: Vec<[f64; 2]> = time_matches(measured.time.iter().copied(), simulated.time.iter().copied())
                .map(|at| [m[at.row], at.value(|i| s[i])])
                .collect();
            let mean = |c: usize| pairs.iter().map(|p| p[c]).sum::<f64>() / pairs.len() as f64;
            let (a, b) = (mean(0), mean(1));
            let (rms, worst) = residual_stats(pairs.iter().map(|p| (p[0] - a) - (p[1] - b)));
            let (low, high) = pairs.iter().fold((f64::MAX, f64::MIN), |(l, h), p| (l.min(p[0]), h.max(p[0])));
            Some([rms, worst, high - low])
        })
        .collect()
}

/// Measured and simulated torque, speed and following error side by side over the common time range.
pub fn overlay_csv(ids: &[&str], measured: &Trace, simulated: &Trace) -> String {
    let names = ["torque", "speed", "following_error"];
    let header: Vec<String> =
        ids.iter().flat_map(|id| names.map(|n| format!("motor.{id}.{n}_measured,motor.{id}.{n}_simulated"))).collect();
    let mut out = format!("time,{}\n", header.join(","));
    let pairs = || measured.motors.iter().zip(&simulated.motors);
    let errors: Vec<(Vec<f64>, Vec<f64>)> = pairs().map(|(m, s)| (m.following_error(), s.following_error())).collect();
    for at in time_matches(measured.time.iter().copied(), simulated.time.iter().copied()) {
        let time = measured.time[at.row];
        let values: Vec<String> = pairs()
            .zip(&errors)
            .flat_map(|((m, s), (m_error, s_error))| {
                [(&m.torque, &s.torque), (&m.speed, &s.speed), (m_error, s_error)]
                    .into_iter()
                    .flat_map(move |(a, b)| [sample(a, at.row), at.value(|i| sample(b, i))])
            })
            .map(|v| format!("{v:.9e}"))
            .collect();
        out += &format!("{time:.9e},{}\n", values.join(","));
    }
    out
}

/// RMS and peak over the common prefix of two time-aligned columns.
pub fn difference(a: &[f64], b: &[f64]) -> (f64, f64) {
    residual_stats(a.iter().zip(b).map(|(a, b)| a - b))
}

/// No overlap or an invalid residual gives two NaNs, since neither statistic can establish agreement.
pub(crate) fn residual_stats(errors: impl Iterator<Item = f64>) -> (f64, f64) {
    let (mut squares, mut peak, mut count) = (0.0, 0.0_f64, 0usize);
    for error in errors {
        if !error.is_finite() {
            return (f64::NAN, f64::NAN);
        }
        squares += error * error;
        peak = peak.max(error.abs());
        count += 1;
    }
    if count == 0 {
        return (f64::NAN, f64::NAN);
    }
    ((squares / count as f64).sqrt(), peak)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_bad_clock_invalidates_the_entire_comparison() {
        for bad in [[0., 0.], [1., 0.], [0., f64::INFINITY], [0., f64::NAN]] {
            let good = [0., 1.];
            assert_eq!(super::time_matches(good.into_iter(), bad.into_iter()).count(), 0);
            assert_eq!(super::time_matches(bad.into_iter(), good.into_iter()).count(), 0);
        }
    }

    /// By hand: measured offsets 1, 3, 1, 3 (mean 2) against 5, 5, 5, 9 (mean 6) leave 0, 2, 0, -2 of difference:
    /// (-1 + 1), (1 + 1), (-1 + 1), (1 - 3): RMS sqrt(8 / 4), worst 2, span 2. A trace without a load has none.
    #[test]
    fn the_load_offset_is_compared_without_its_mean() {
        let trace = |loads: Vec<Vec<f64>>| Trace {
            time: vec![0., 1., 2., 3.],
            motors: vec![MotorTrace { angle: vec![10.; 4], ..MotorTrace::default() }],
            loads,
            ..Trace::default()
        };
        let (m, s) = (trace(vec![vec![11., 13., 11., 13.]]), trace(vec![vec![15., 15., 15., 19.]]));
        let [rms, worst, span] = load_offsets(&m, &s)[0].unwrap();
        assert!((rms - 2_f64.sqrt()).abs() < 1e-12 && worst == 2.0 && span == 2.0, "{rms} {worst} {span}");
        assert_eq!(load_offsets(&trace(vec![]), &s), [None]);
    }

    #[test]
    fn shifted_trace_and_export_share_only_the_two_interpolated_samples() {
        let trace = |time: Vec<f64>, values: Vec<f64>| Trace {
            time,
            motors: vec![MotorTrace {
                setpoint: values.clone(),
                angle: vec![0.; values.len()],
                speed: values.clone(),
                torque: values,
            }],
            ..Trace::default()
        };
        let a = trace(vec![0., 1., 2., 3.], vec![99., 5., 4., 99.]);
        let b = trace(vec![0.5, 2.5], vec![1., 5.]);
        // 2t gives 2 and 4, so residuals are 3 and 0, RMS sqrt(9/2).
        assert_eq!(differences(&a, &b), [[4.5_f64.sqrt(), 3., 4.5_f64.sqrt(), 3.]]);
        let csv = overlay_csv(&["a"], &a, &b);
        assert_eq!(csv.lines().count(), 3);
        assert!(csv.lines().nth(1).unwrap().starts_with("1.000000000e0,5.000000000e0,2.000000000e0,"));
        let missing = trace(vec![4., 5.], vec![0., 1.]);
        assert!(differences(&a, &missing)[0].iter().all(|n| n.is_nan()));
        assert_eq!(overlay_csv(&["a"], &a, &missing).lines().count(), 1);
    }

    #[test]
    fn trace_error_uses_only_pairs_and_needs_valid_observations() {
        // Differences 3 and -4 give RMS sqrt((9 + 16) / 2), peak 4 in either order.
        let (a, b) = ([4.0, 1.0, 8.0], [1.0, 5.0]);
        let expected = (12.5_f64.sqrt(), 4.0);
        assert_eq!(difference(&a, &b), expected);
        assert_eq!(difference(&b, &a), expected);
        for missing in [&[][..], &[f64::NAN], &[f64::INFINITY]] {
            let (rms, peak) = difference(&a, missing);
            assert!(rms.is_nan() && peak.is_nan());
        }
    }

    /// A jerk-limited start, a row every millisecond: jerk 1000 m/s³ for 13.5 ms, then none (the step lies between rows
    /// 13 and 14). Every row's speed and acceleration are the curve's own: a = j min(t, T), v = j t² / 2 up to T and
    /// j T (t - T / 2) after it.
    /// What the app writes for a German Excel is read as the same table with points; a thousand grouped in it, which would
    /// have two points then, is refused.
    #[test]
    fn a_table_with_semicolons_has_decimal_commas() {
        let names = ["time".to_string(), "x".to_string()];
        let read = |text: &str| columns(text, &names);
        let points = read("time[s],y,x[m]\n0.5,7,1.25e-1\n1,8,-2\n").unwrap();
        assert_eq!(points, [[0.5, 1.0], [0.125, -2.0]]);
        assert_eq!(read("time[s];y;x[m]\n0,5;7;1,25e-1\n1;8;-2\n").unwrap(), points);
        assert!(read("time;x\n0,5;1.234,5\n").is_err());
    }

    #[test]
    fn the_rates_of_a_row_are_those_of_the_piecewise_cubic_through_it() {
        let (j, big_t) = (1000.0, 0.0135);
        let x = |t: f64| {
            if t <= big_t {
                j * t.powi(3) / 6.0
            } else {
                j * big_t.powi(3) / 6.0 + j * big_t * big_t / 2.0 * (t - big_t) + j * big_t / 2.0 * (t - big_t).powi(2)
            }
        };
        let points: Vec<(f64, Vec<f64>)> = (0..30).map(|i| (i as f64 * 1e-3, vec![x(i as f64 * 1e-3)])).collect();
        for k in 0..points.len() {
            let t = points[k].0;
            let (v, a) = if t <= big_t { (j * t * t / 2.0, j * t) } else { (j * big_t * (t - big_t / 2.0), j * big_t) };
            let [speed, acc] = slopes(&points, k);
            assert!((speed[0] - v).abs() < 1e-9 && (acc[0] - a).abs() < 1e-6, "row {k}: {speed:?} {acc:?}, {v} {a}");
        }
    }
}
