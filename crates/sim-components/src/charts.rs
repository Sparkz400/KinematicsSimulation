//! The numbers behind the views that show a drive's real torque and the tool's real error, for the app and the sizing
//! report alike: the torque-speed chart per motor with its limits, the RMS point, the tool's error split normal and
//! tangential to the path, a histogram, the torque split stacked, the utilisation of the drive over time, and the
//! spectrum. Everything works on a run's signals as columns (one value per millisecond, the first column the time).

use crate::drive::{DriveParams, WINDING_PER_DC_LINK};
use sim_core::{SignalInfo, TORQUE_PARTS};

/// How many speeds the torque-speed chart's curves are sampled at, from the highest speed backwards to the highest
/// forwards: odd, so that standstill is one of them.
pub const CURVE_POINTS: usize = 241;

/// A motor's torque-speed chart: lines of (speed rad/s, torque N m), each as [highest, lowest].
#[derive(Debug, Clone, PartialEq)]
pub struct TorqueSpeed {
    /// What motor and drive give at most (`DriveParams::torque_curve`): the peak torque, faded or field-weakened.
    pub peak: [Vec<[f64; 2]>; 2],
    /// The continuous (S1) rating as the motor-s1 verdict has it (`analysis::s1_torque`): from k_t I_0 at standstill to the
    /// rated torque at the rated speed, and on along that line. Empty where the verdict has none (no stall current).
    pub s1: [Vec<[f64; 2]>; 2],
    /// What the winding's voltage leaves at the DC link `dc_voltage` (`DriveParams::voltage_limited_torque`).
    pub voltage: [Vec<[f64; 2]>; 2],
    /// The torque of the drive's maximum current (`ratings.drive_max_current_a`); `None` without that limit.
    pub current_limit: Option<f64>,
    pub dc_voltage: f64,
}

/// The chart of `drive` with the DC link at `dc_voltage`, its curves sampled at `CURVE_POINTS` speeds up to a tenth
/// beyond the highest of the no-load speed and the speed limit.
// shortcut: no S3 line, as no catalogue the simulator reads gives S3 data; add it with that data.
pub fn torque_speed(drive: &DriveParams, dc_voltage: f64) -> TorqueSpeed {
    let top = 1.1 * drive.no_load_speed.max(drive.max_speed);
    let speeds: Vec<f64> =
        (0..CURVE_POINTS).map(|i| top * (2.0 * i as f64 / (CURVE_POINTS - 1) as f64 - 1.0)).collect();
    let line = |f: &dyn Fn(f64) -> (f64, f64)| -> [Vec<[f64; 2]>; 2] {
        let pairs: Vec<_> = speeds.iter().map(|&w| (w, f(w))).collect();
        [pairs.iter().map(|&(w, (_, high))| [w, high]).collect(), pairs.iter().map(|&(w, (low, _))| [w, low]).collect()]
    };
    // The verdict's line, from the same source (`DriveParams::s1_torque`, `analysis::s1_torque`).
    // Straight but for its kink at standstill and, where it falls to nothing before `top` (a static torque well above the
    // rated one), at that speed; a printed curve kinks at each of its points.
    // No line where the verdict has none (no stall current, no printed curve).
    let (still, rated) = (drive.s1_torque(0.0), drive.s1_torque(drive.rated_speed));
    let mut speeds = vec![0.0, top];
    if !drive.s1_curve.is_empty() {
        speeds.splice(1..1, drive.s1_curve.iter().map(|p| p[0]).filter(|w| *w > 0.0 && *w < top));
    } else if let (Some(still), Some(rated)) = (still, rated) {
        let zero = drive.rated_speed * still / (still - rated);
        if still > rated && zero < top {
            speeds.insert(1, zero);
        }
    }
    let speeds: Vec<f64> = speeds.iter().rev().map(|w| -w).chain(speeds[1..].iter().copied()).collect();
    let s1 = |sign: f64| speeds.iter().filter_map(|&w| Some([w, sign * drive.s1_torque(w)?])).collect::<Vec<_>>();
    TorqueSpeed {
        peak: line(&|w| drive.torque_curve(w)),
        s1: [s1(1.0), s1(-1.0)],
        voltage: line(&|w| drive.voltage_limited_torque(w, dc_voltage)),
        current_limit: drive.drive_max_current.is_finite().then(|| drive.torque_of(drive.drive_max_current)),
        dc_voltage,
    }
}

/// The DC link a run's chart is drawn at: the lowest the run's `dc_link_voltage` signal saw (the voltage limit binds
/// hardest there), or the bus the drive is set to where the run has none.
pub fn dc_link_of(drive: &DriveParams, dc_link: Option<&[f64]>) -> f64 {
    dc_link.and_then(|v| v.iter().copied().filter(|u| *u > 0.0).reduce(f64::min)).unwrap_or(drive.bus_voltage)
}

/// The RMS point of a cycle, (mean |speed|, sqrt(mean torque²)): where the motor sits on its S1 curve thermally.
/// Equally spaced samples. Only simultaneous observations contribute.
pub fn rms_point(speed: &[f64], torque: &[f64]) -> [f64; 2] {
    rms_pairs(speed.iter().zip(torque).map(|(&w, &t)| [w, t]))
}

/// As `rms_point`, for paired observations already in display units.
pub fn rms_pairs(points: impl ExactSizeIterator<Item = [f64; 2]>) -> [f64; 2] {
    let n = points.len().max(1) as f64;
    let (speed, squares) = points.fold((0.0, 0.0), |(s, q), [w, t]| (s + w.abs(), q + t * t));
    [speed / n, (squares / n).sqrt()]
}

impl TorqueSpeed {
    /// Actual samples with least signed vertical clearance to each displayed
    /// envelope. Chart coordinates on input and output. No extrapolation.
    /// These are visual landmarks, not a substitute for the drive verdicts.
    pub fn closest(&self, points: &[[f64; 2]]) -> Vec<(&'static str, [f64; 2])> {
        fn at(line: &[[f64; 2]], x: f64) -> Option<f64> {
            let i = line.partition_point(|p| p[0] < x);
            let &[right, y] = line.get(i)?;
            if x == right {
                return Some(y);
            }
            let &[left, a] = line.get(i.checked_sub(1)?)?;
            Some(a + (x - left) / (right - left) * (y - a))
        }
        let mut out = Vec::new();
        for (name, lines) in
            [("charts-peak", &self.peak), ("charts-s1", &self.s1), ("charts-voltage-limit", &self.voltage)]
        {
            if lines[0].is_empty() && lines[1].is_empty() {
                continue;
            }
            let mut least = f64::INFINITY;
            let mut closest = None;
            for &[x, y] in points {
                if !x.is_finite() || !y.is_finite() {
                    continue;
                }
                let upper = at(&lines[0], x).map_or(f64::INFINITY, |limit| limit - y);
                let lower = at(&lines[1], x).map_or(f64::INFINITY, |limit| y - limit);
                let clearance = upper.min(lower);
                if clearance.is_finite() && clearance < least {
                    least = clearance;
                    closest = Some((name, [x, y]));
                }
            }
            out.extend(closest);
        }
        if self.current_limit.is_some()
            && let Some(&p) = points
                .iter()
                .filter(|p| p.iter().all(|v| v.is_finite()))
                .max_by(|a, b| a[1].abs().total_cmp(&b[1].abs()))
        {
            out.push(("charts-current-limit", p));
        }
        out
    }
}

/// Keep actual pairs in time order, including both axes' extremes in each stretch
/// (for a budget of at least four). A fixed stride can miss an entire periodic load.
pub fn scatter(points: &[[f64; 2]], most: usize) -> Vec<[f64; 2]> {
    if points.len() <= most {
        return points.to_vec();
    }
    if most < 4 {
        return points[..most].to_vec();
    }
    let mut out = Vec::with_capacity(most);
    for chunk in points.chunks(points.len().div_ceil(most / 4)) {
        let mut indices = [0; 4];
        for (i, p) in chunk.iter().enumerate().skip(1) {
            for axis in 0..2 {
                let low = 2 * axis;
                let high = low + 1;
                if p[axis] < chunk[indices[low]][axis] {
                    indices[low] = i;
                }
                if p[axis] > chunk[indices[high]][axis] {
                    indices[high] = i;
                }
            }
        }
        indices.sort_unstable();
        for (k, &index) in indices.iter().enumerate() {
            if k == 0 || index != indices[k - 1] {
                out.push(chunk[index]);
            }
        }
    }
    out
}

/// An error vector split against the direction of motion: (normal, tangential). The normal part is the length of what
/// is across the direction (the contour error), the tangential the signed part along it: with the error as setpoint
/// less actual, positive is lagging behind. With no motion (`direction` zero) all of it is normal.
pub fn split(error: &[f64], direction: &[f64]) -> (f64, f64) {
    let length = direction.iter().map(|d| d * d).sum::<f64>().sqrt();
    let total = error.iter().map(|e| e * e).sum::<f64>();
    if length <= 0.0 {
        return (total.sqrt(), 0.0);
    }
    let along = error.iter().zip(direction).map(|(e, d)| e * d).sum::<f64>() / length;
    ((total - along * along).max(0.0).sqrt(), along)
}

/// The tool's real error over a run (`split`): the plan at each sample's time less where the tool really is (`axis_errors`;
/// belt stretch and sag included, not the drives' encoder-side `following_error`), against the direction of
/// their speed setpoints: of the axes in m (its place) in m, and of the axes in rad (its turn, an arm's
/// orientation) the length in rad, apart, so that metres and radians are never added.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ToolError {
    pub time: Vec<f64>,
    /// Whether the machine has axes in m; without them `normal` and `tangential` are all zero.
    pub place: bool,
    pub normal: Vec<f64>,
    pub tangential: Vec<f64>,
    /// Empty on a machine without axes in rad.
    pub angle: Vec<f64>,
}

/// Per axis whose unit is `unit`, the tool's error (docs/model-reference.md, "Tool position error"): the plan at the
/// sample's time less where the tool is, `axis.<id>.position_setpoint` run on by `setpoint_age` with the speed and
/// acceleration setpoints (`Controller::plan_now`, which the analysis measures against), less `axis.<id>.position`. A run
/// without `setpoint_age` (a file from before it) has the age worked out from its own timing (`setpoint_age_of`). Each
/// with its axis's speed setpoint, where the run has it.
pub fn axis_errors<'a>(
    signals: &[SignalInfo],
    columns: &'a [Vec<f64>],
    unit: &str,
) -> Vec<(Vec<f64>, Option<&'a [f64]>)> {
    let find = |id: &str| signals.iter().position(|s| s.id == id).map(|i| columns[i].as_slice());
    let rebuilt = match find("setpoint_age") {
        Some(_) => None,
        None => {
            let held: Vec<&[f64]> = (signals.iter().zip(columns))
                .filter(|(s, _)| s.id.starts_with("axis.") && s.id.ends_with("_setpoint"))
                .map(|(_, c)| c.as_slice())
                .collect();
            columns.first().map(|time| setpoint_age_of(time, &held))
        }
    };
    let age = find("setpoint_age").or(rebuilt.as_deref());
    signals
        .iter()
        .zip(columns)
        .filter(|(s, _)| s.unit == unit && s.id.starts_with("axis.") && s.id.ends_with(".position"))
        .filter_map(|(s, actual)| {
            let set = find(&format!("{}_setpoint", s.id))?;
            let (vel, acc) = (
                find(&s.id.replace(".position", ".velocity_setpoint")),
                find(&s.id.replace(".position", ".acceleration_setpoint")),
            );
            let error = (0..actual.len())
                .map(|i| {
                    let t = age.map_or(0.0, |a| a[i]);
                    let at = |c: Option<&[f64]>| c.map_or(0.0, |c| c[i]);
                    set[i] + (at(vel) + 0.5 * at(acc) * t) * t - actual[i]
                })
                .collect();
            Some((error, vel))
        })
        .collect()
}

/// The signal `setpoint_age` of a run recorded without it, from the run's own timing: its times `time` (the simulation's,
/// from 0) and its held setpoints `held`. The profile cycle T is the shortest time between two samples whose setpoints
/// differ (the sample period where they differ at every sample or only once), and the controller sets them at every
/// multiple of T in the step from there (`Controller::update`), after the sample of that moment (the CLI's `run` samples
/// before each step): at t > 0 the age is t less the last multiple of T before it, (0, T], and 0 at t = 0. A run
/// sampled at a multiple of its profile cycle above one (the CLI's `--every` past it) reads T as its sample period: the
/// file does not hold the cycle then.
pub fn setpoint_age_of(time: &[f64], held: &[&[f64]]) -> Vec<f64> {
    let moved: Vec<f64> = (1..time.len()).filter(|&i| held.iter().any(|c| c[i] != c[i - 1])).map(|i| time[i]).collect();
    let period = time.windows(2).map(|w| w[1] - w[0]).filter(|h| *h > 0.0).fold(f64::INFINITY, f64::min);
    let between = moved.windows(2).map(|w| w[1] - w[0]).fold(f64::INFINITY, f64::min);
    let cycle = if between.is_finite() { between.max(period) } else { period };
    if !cycle.is_finite() {
        return vec![0.0; time.len()];
    }
    // Ticks at whole multiples of the cycle, read with a tolerance for the times' rounding.
    time.iter().map(|&t| if t <= 0.0 { 0.0 } else { t - cycle * ((t / cycle - 1e-6).ceil() - 1.0) }).collect()
}

/// The `ToolError` of a run's columns (`axis_errors`); `None` where the run has no axis positions with setpoints (a
/// trace).
pub fn tool_error(signals: &[SignalInfo], columns: &[Vec<f64>]) -> Option<ToolError> {
    let axes = |unit: &str| axis_errors(signals, columns, unit);
    let (place, turn) = (axes("m"), axes("rad"));
    if place.is_empty() && turn.is_empty() {
        return None;
    }
    let time = columns.first()?.clone();
    let mut out = ToolError { time, place: !place.is_empty(), ..ToolError::default() };
    for i in 0..out.time.len() {
        let error: Vec<f64> = place.iter().map(|(e, _)| e[i]).collect();
        let direction: Vec<f64> = place.iter().map(|(_, v)| v.map_or(0.0, |v| v[i])).collect();
        let (normal, tangential) = split(&error, &direction);
        out.normal.push(normal);
        out.tangential.push(tangential);
        if !turn.is_empty() {
            out.angle.push(turn.iter().map(|(e, _)| e[i] * e[i]).sum::<f64>().sqrt());
        }
    }
    Some(out)
}

/// A histogram of `values` in `bins` bins of equal width from the lowest to the highest: (lower edge, upper edge, how
/// many). Empty for no values.
pub fn histogram(values: &[f64], bins: usize) -> Vec<(f64, f64, usize)> {
    let Some(low) = values.iter().copied().reduce(f64::min) else { return Vec::new() };
    let high = values.iter().copied().fold(low, f64::max);
    let (bins, width) = (bins.max(1), ((high - low) / bins.max(1) as f64).max(f64::MIN_POSITIVE));
    let mut counts = vec![0; bins];
    for v in values {
        counts[(((v - low) / width) as usize).min(bins - 1)] += 1;
    }
    counts.into_iter().enumerate().map(|(i, n)| (low + i as f64 * width, low + (i + 1) as f64 * width, n)).collect()
}

/// A motor's torque split (`TORQUE_PARTS`, the signals `motor.<id>.torque_<part>`) as the run has it: (part, values),
/// in the order of `TORQUE_PARTS`; empty where the machine reports none.
pub fn torque_parts<'a>(
    signals: &[SignalInfo],
    columns: &'a [Vec<f64>],
    motor: &str,
) -> Vec<(&'static str, &'a [f64])> {
    TORQUE_PARTS
        .iter()
        .filter_map(|part| {
            let id = format!("motor.{motor}.torque_{part}");
            signals.iter().position(|s| s.id == id).map(|i| (*part, columns[i].as_slice()))
        })
        .collect()
}

/// Parts stacked: the first, the first two added, and so on; the last line is their sum, the motor torque.
pub fn stack(parts: &[&[f64]]) -> Vec<Vec<f64>> {
    let mut sum = vec![0.0; parts.iter().map(|p| p.len()).min().unwrap_or(0)];
    parts
        .iter()
        .map(|part| {
            sum.iter_mut().zip(*part).for_each(|(s, p)| *s += p);
            sum.clone()
        })
        .collect()
}

/// The torque the drive has available at a speed in the direction of `torque`: the torque-speed curve
/// (`DriveParams::torque_curve`), and the torque of the drive's maximum current where that is lower.
pub fn available_torque(drive: &DriveParams, speed: f64, torque: f64) -> f64 {
    let (low, high) = drive.torque_curve(speed);
    let curve = if torque >= 0.0 { high } else { -low };
    if drive.drive_max_current.is_finite() { curve.min(drive.torque_of(drive.drive_max_current)) } else { curve }
}

/// How much of what is available at its speed a torque uses (`available_torque`): 1 is all of it. Infinite where
/// nothing is available and some torque is asked.
pub fn torque_utilisation(drive: &DriveParams, speed: f64, torque: f64) -> f64 {
    let available = available_torque(drive, speed, torque);
    if torque == 0.0 {
        0.0
    } else if available > 0.0 {
        torque.abs() / available
    } else {
        f64::INFINITY
    }
}

/// The current the winding may carry: the motor's maximum current, or the drive's where that is lower.
pub fn current_limit(drive: &DriveParams) -> f64 {
    drive.max_current.min(drive.drive_max_current)
}

/// One line of the utilisation timeline (`utilisation`): its name (a translation key) and its share of its limit per
/// sample.
pub type Share = (&'static str, Vec<f64>);

/// A motor's utilisation over a run, each as a share of its limit, 1 at the limit: torque against what is available at
/// its speed; the phase current (q and d) against `current_limit`; the drive's two overload image nodes against the
/// image's trip level (with effects.drive_overload); winding and housing rise against the rated rise (the housing's
/// against `ratings.housing_max_rise_k` where the config has it, else the same; with
/// effects.winding_heating; the housing's with effects.motor_thermal_nodes); and the DC link voltage against the
/// overvoltage trip, with the braking threshold below it. Only the lines whose signals the run has and whose effect
/// was on.
pub fn utilisation(drive: &DriveParams, signals: &[SignalInfo], columns: &[Vec<f64>], motor: &str) -> Vec<Share> {
    let get = |name: &str| {
        let id = format!("motor.{motor}.{name}");
        signals.iter().position(|s| s.id == id).map(|i| columns[i].as_slice())
    };
    let mut out = Vec::new();
    if let (Some(speed), Some(torque)) = (get("speed"), get("torque")) {
        let share = speed.iter().zip(torque).map(|(w, t)| torque_utilisation(drive, *w, *t)).collect();
        out.push(("charts-torque", share));
    }
    if let Some(current) = get("current") {
        let d = get("d_current");
        let limit = current_limit(drive);
        let share = (0..current.len()).map(|i| current[i].hypot(d.map_or(0.0, |d| d[i])) / limit).collect();
        out.push(("charts-current", share));
    }
    if let (Some(o), Some(image), Some(chip)) =
        (&drive.overload, get("drive_overload_image"), get("drive_overload_chip"))
    {
        out.push(("charts-overload-slow", image.iter().zip(chip).map(|(i, c)| (i - c) / o.trip).collect()));
        out.push(("charts-overload-chip", chip.iter().map(|c| c / o.trip).collect()));
        // The trip is on their sum.
        out.push(("charts-overload-total", image.iter().map(|i| i / o.trip).collect()));
    }
    if drive.heating {
        if let Some(rise) = get("winding_temperature") {
            out.push(("charts-winding", rise.iter().map(|r| r / drive.rated_rise).collect()));
        }
        if let (Some(_), Some(rise)) = (drive.thermal_nodes, get("housing_temperature")) {
            out.push(("charts-housing", rise.iter().map(|r| r / drive.housing_max_rise).collect()));
        }
    }
    if let (true, Some(u)) =
        (drive.dc_link && drive.overvoltage.is_finite() && drive.overvoltage > 0.0, get("dc_link_voltage"))
    {
        out.push(("charts-dc-link", u.iter().map(|u| u / drive.overvoltage).collect()));
    }
    out
}

/// The DC link's braking threshold as a share of its overvoltage trip, for the utilisation timeline; `None` without
/// the DC link simulated.
pub fn braking_share(drive: &DriveParams) -> Option<f64> {
    (drive.dc_link && drive.overvoltage.is_finite() && drive.overvoltage > 0.0)
        .then(|| drive.braking_threshold / drive.overvoltage)
}

/// The amplitude spectrum of samples `dt` apart: (frequency Hz, amplitude) from 0 to the Nyquist frequency. Of the
/// samples, zero-padded to a power of two, mean removed, through a Hann window; a sine of amplitude A on a bin gives A there.
/// Empty for fewer than 8 samples.
pub fn spectrum(values: &[f64], dt: f64) -> Vec<[f64; 2]> {
    if values.len() < 8 {
        return Vec::new();
    }
    let n = values.len().next_power_of_two();
    let amplitudes = hann_amplitudes(values, n);
    amplitudes.iter().enumerate().map(|(k, a)| [k as f64 / (n as f64 * dt), *a]).collect()
}

/// A spectrogram of samples `dt` apart: frames of `frame` samples (a power of two) every half frame, each frame's
/// amplitudes as `spectrum` gives them. With the time of each frame's middle and the bin width in Hz.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Spectrogram {
    pub times: Vec<f64>,
    pub bin_hz: f64,
    pub frames: Vec<Vec<f64>>,
}

/// The `Spectrogram` of `values`, whose first sample is at `start` s.
pub fn spectrogram(values: &[f64], dt: f64, start: f64, frame: usize) -> Spectrogram {
    let frame = frame.next_power_of_two().max(8);
    let hop = frame / 2;
    let mut out = Spectrogram { bin_hz: 1.0 / (frame as f64 * dt), ..Spectrogram::default() };
    let mut at = 0;
    while at + frame <= values.len() {
        out.times.push(start + (at + frame / 2) as f64 * dt);
        out.frames.push(hann_amplitudes(&values[at..at + frame], frame));
        at += hop;
    }
    out
}

/// The amplitudes of bins 0 to n / 2 of the samples zero-padded to `n` (a power of two), mean removed, Hann-windowed over
/// the real samples and scaled by 2 / the window's sum, so that a sine on a bin shows its amplitude.
fn hann_amplitudes(values: &[f64], n: usize) -> Vec<f64> {
    let m = values.len();
    let mean = values.iter().sum::<f64>() / m as f64;
    let window = |i: usize| 0.5 - 0.5 * (std::f64::consts::TAU * i as f64 / m as f64).cos();
    let mut re: Vec<f64> = values.iter().enumerate().map(|(i, v)| (v - mean) * window(i)).collect();
    re.resize(n, 0.0);
    let mut im = vec![0.0; n];
    fft(&mut re, &mut im);
    let scale = 2.0 / (0..m).map(window).sum::<f64>();
    (0..=n / 2).map(|k| re[k].hypot(im[k]) * scale).collect()
}

/// The discrete Fourier transform in place, radix 2 (the length a power of two): X_k = sum x_j e^(-2 pi i j k / n).
fn fft(re: &mut [f64], im: &mut [f64]) {
    let n = re.len();
    let mut j = 0;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;
        if i < j {
            re.swap(i, j);
            im.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let angle = -std::f64::consts::TAU / len as f64;
        // The level's twiddle factors, once, not at every butterfly.
        let twiddle: Vec<(f64, f64)> =
            (0..len / 2).map(|k| ((angle * k as f64).cos(), (angle * k as f64).sin())).collect();
        for start in (0..n).step_by(len) {
            for (k, &(wr, wi)) in twiddle.iter().enumerate() {
                let (a, b) = (start + k, start + k + len / 2);
                let (tr, ti) = (re[b] * wr - im[b] * wi, re[b] * wi + im[b] * wr);
                (re[b], im[b]) = (re[a] - tr, im[a] - ti);
                (re[a], im[a]) = (re[a] + tr, im[a] + ti);
            }
        }
        len <<= 1;
    }
}

/// The voltage limit at a DC link, as the winding gets it (`WINDING_PER_DC_LINK`), for labels.
pub fn winding_voltage(dc_voltage: f64) -> f64 {
    WINDING_PER_DC_LINK * dc_voltage
}

#[cfg(test)]
mod tests {
    /// At x=1.5 the interpolated upper limit is 3.5. The 3.6 sample
    /// exceeds it by 0.1, though larger x and y both occur elsewhere.
    #[test]
    fn least_clearance_uses_the_pairs_before_thinning_and_both_signs() {
        let chart = super::TorqueSpeed {
            peak: [vec![[0., 6.], [1., 5.], [2., 2.]], vec![[0., -6.], [2., -6.]]],
            s1: [vec![], vec![]],
            voltage: [vec![], vec![]],
            current_limit: Some(6.),
            dc_voltage: 0.,
        };
        let points = [[0., 5.], [1.5, 3.6], [2., 0.], [3., 10.]];
        assert_eq!(chart.closest(&points), vec![("charts-peak", [1.5, 3.6]), ("charts-current-limit", [3., 10.])]);
        assert_eq!(chart.closest(&[[0., -7.], [1.5, 3.6]])[0].1, [0., -7.]);
    }
    use super::*;
    use crate::drive::FieldWeakening;

    /// The transform is the sum it is defined by: X_k = sum x_j e^(-2 pi i j k / n), at 1e-12 of the largest term, for a
    /// length of 64 (the twiddle factors are made once per level, not per butterfly).
    #[test]
    fn the_fft_is_the_discrete_fourier_transform() {
        let n = 64;
        let x: Vec<f64> = (0..n).map(|j| ((j * j) as f64 * 0.37).sin() + 0.1 * j as f64).collect();
        let (mut re, mut im) = (x.clone(), vec![0.0; n]);
        fft(&mut re, &mut im);
        for k in 0..n {
            let (mut sr, mut si) = (0.0, 0.0);
            for (j, v) in x.iter().enumerate() {
                let a = -std::f64::consts::TAU * (j * k) as f64 / n as f64;
                (sr, si) = (sr + v * a.cos(), si + v * a.sin());
            }
            assert!((re[k] - sr).abs() < 1e-12 * 100.0 && (im[k] - si).abs() < 1e-12 * 100.0, "bin {k}");
        }
    }

    /// A drive without field weakening: kt = kE = 1 N m/A, R = 2 Ohm, 10 A at most, peak 10 N m, rated 4 N m at
    /// 100 rad/s, no-load 200 rad/s, on a DC link of 300 V.
    fn drive() -> DriveParams {
        DriveParams {
            kt: 1.0,
            ke: 1.0,
            resistance: 2.0,
            max_current: 10.0,
            saturation: 0.0,
            peak_torque: 10.0,
            rated_torque: 4.0,
            rated_speed: 100.0,
            no_load_speed: 200.0,
            max_speed: 200.0,
            bus_voltage: 300.0,
            drive_max_current: f64::INFINITY,
            field_weakening: None,
            ..crate::drive::tests::params()
        }
    }

    /// Without field weakening the steady winding meets R i + kE w = U: at 400 rad/s on 300 V the winding has
    /// sqrt(3/2) * 300 = 367.42 V, so motoring i = (367.42 - 400) / 2 < 0, none; at 300 rad/s (367.42 - 300) / 2 =
    /// 33.7 A, held at 10 A, 10 N m; at 360 rad/s 3.712 A, 3.712 N m. Braking at 360 rad/s: (367.42 + 360) / 2, held at
    /// 10 A. The chart's curve at each of its speeds is the motor model's.
    #[test]
    fn the_voltage_limit_without_field_weakening_is_the_hand_calculated_one_and_the_chart_follows_it() {
        let p = drive();
        let u = WINDING_PER_DC_LINK * 300.0;
        assert!((u - 367.423).abs() < 1e-3);
        assert_eq!(p.voltage_limited_torque(400.0, 300.0).1, 0.0);
        assert_eq!(p.voltage_limited_torque(300.0, 300.0).1, 10.0);
        let at_360 = p.voltage_limited_torque(360.0, 300.0);
        assert!((at_360.1 - (u - 360.0) / 2.0).abs() < 1e-12 && (at_360.1 - 3.7117).abs() < 1e-4, "{at_360:?}");
        assert_eq!(at_360.0, -10.0);
        assert_eq!(p.voltage_limited_torque(-360.0, 300.0), (-at_360.1, 10.0));
        let chart = torque_speed(&p, 300.0);
        assert_eq!(chart.voltage[0].len(), CURVE_POINTS);
        for (high, low) in chart.voltage[0].iter().zip(&chart.voltage[1]) {
            let (l, h) = p.voltage_limited_torque(high[0], 300.0);
            assert!(high[1] == h && low[1] == l && high[0] == low[0]);
        }
        // Standstill is sampled, and the speeds reach 1.1 times the no-load speed.
        assert!(chart.voltage[0].iter().any(|p| p[0] == 0.0));
        assert!((chart.peak[0].last().unwrap()[0] - 220.0).abs() < 1e-9);
    }

    /// With field weakening the voltage limit at 540 V is the d-q model's of the drive's own test
    /// (`the_voltage_limit_gives_the_hand_calculated_torque_from_r_l_and_the_dc_link`): 15.614 N m at 600 rad/s by hand,
    /// and it does not stop at the peak torque, which `torque_curve` caps at.
    #[test]
    fn the_voltage_limit_with_field_weakening_is_the_d_q_models() {
        let kt: f64 = 6.0 / 4.7;
        let inductance = kt * kt / (2.0 * 4.0 * 13.0);
        let p = DriveParams {
            kt,
            ke: kt,
            inductance,
            max_current: 15.1,
            peak_torque: 12.0,
            max_voltage: WINDING_PER_DC_LINK * 540.0,
            field_weakening: Some(FieldWeakening { pole_pairs: 4.0, d_inductance: inductance }),
            ..drive()
        };
        let at_600 = p.voltage_limited_torque(600.0, 540.0).1;
        assert!((at_600 - 15.614).abs() < 2e-3, "{at_600} N m");
        assert_eq!(p.torque_curve(600.0).1, 12.0);
    }

    /// The RMS point of speeds 1, -3, 2, 0 rad/s and torques 1, -2, 3, 0 N m: mean |speed| 6 / 4 = 1.5, RMS torque
    /// sqrt((1 + 4 + 9 + 0) / 4) = sqrt(3.5) = 1.8708.
    #[test]
    fn the_rms_point_is_the_root_mean_square_torque_at_the_mean_speed() {
        let [speed, torque] = rms_point(&[1.0, -3.0, 2.0, 0.0], &[1.0, -2.0, 3.0, 0.0]);
        assert_eq!(speed, 1.5);
        assert!((torque - 3.5f64.sqrt()).abs() < 1e-12 && (torque - 1.8708).abs() < 1e-4);
        // Only one simultaneous observation in each case: |-3| = 3, sqrt((-4)^2) = 4.
        assert_eq!(rms_point(&[-3.0, 100.0], &[-4.0]), [3.0, 4.0]);
        assert_eq!(rms_point(&[-3.0], &[-4.0, 100.0]), [3.0, 4.0]);
    }

    #[test]
    fn a_scatter_plot_keeps_pairs_in_order_and_within_budget() {
        let points = [[0., 0.], [1., 9.], [-3., 1.], [4., 2.], [2., -7.], [0., 0.]];
        assert_eq!(scatter(&points, 4), points[1..5]);
        assert_eq!(scatter(&points, 6), points);
        assert!(scatter(&points, 0).is_empty());
        assert_eq!(scatter(&[[1., 2.]; 20], 4), [[1., 2.]]);
    }

    /// On a straight line along (3, 4) (unit (0.6, 0.8)) an error of (1, 0) mm: along it 0.6 mm (lagging), across it
    /// sqrt(1 - 0.36) = 0.8 mm. An error of (0, 2) mm with the motion along x: 2 mm across, none along. Standing still,
    /// all of it is across.
    #[test]
    fn a_known_offset_on_a_straight_line_splits_into_its_normal_and_tangential_parts() {
        let (normal, along) = split(&[1e-3, 0.0], &[3.0, 4.0]);
        assert!((normal - 0.8e-3).abs() < 1e-15 && (along - 0.6e-3).abs() < 1e-15, "{normal} {along}");
        assert_eq!(split(&[0.0, 2e-3], &[0.5, 0.0]), (2e-3, 0.0));
        let (normal, along) = split(&[-1e-3, 0.0], &[0.5, 0.0]);
        assert!(normal == 0.0 && along == -1e-3);
        assert_eq!(split(&[3e-3, 4e-3], &[0.0, 0.0]), (5e-3, 0.0));
        // The same from a run's columns: two axes in m, the motion along x, the error 1 mm along and 2 mm across, each
        // sample taken as its setpoints were set.
        let signals = [
            "time",
            "setpoint_age",
            "axis.x.position",
            "axis.x.position_setpoint",
            "axis.x.velocity_setpoint",
            "axis.y.position",
            "axis.y.position_setpoint",
        ]
        .map(|id| SignalInfo::new(id, "k", "q", if id == "time" { "s" } else { "m" }));
        let columns = vec![
            vec![0.0, 1e-3],
            vec![0.0, 0.0],
            vec![0.1, 0.2],
            vec![0.101, 0.201],
            vec![0.2, 0.2],
            vec![0.0, 0.0],
            vec![2e-3, -2e-3],
        ];
        let e = tool_error(&signals, &columns).unwrap();
        let near = |v: &[f64], x: f64| v.iter().all(|v| (v - x).abs() < 1e-15);
        assert!(near(&e.normal, 2e-3) && near(&e.tangential, 1e-3) && e.angle.is_empty() && e.place, "{e:?}");
    }

    /// A machine with one axis in rad only: no place, the error is the angle 0.01 rad (setpoint 0.2 less actual 0.19).
    #[test]
    fn a_machine_without_an_axis_in_metres_has_its_error_in_the_angle() {
        let signals = ["time", "axis.a.position", "axis.a.position_setpoint"]
            .map(|id| SignalInfo::new(id, "k", "q", if id == "time" { "s" } else { "rad" }));
        let columns = vec![vec![0.0, 1e-3], vec![0.19, 0.19], vec![0.2, 0.2]];
        let e = tool_error(&signals, &columns).unwrap();
        assert!(!e.place && e.normal.iter().all(|v| *v == 0.0), "{e:?}");
        assert!(e.angle.iter().all(|v| (v - 0.01).abs() < 1e-12), "{e:?}");
    }

    /// The setpoint held 0.8 ms at 1 m/s and 10 m/s²: the plan now is 0.1 + (1 + 5 * 0.0008) * 0.0008 = 0.1008032 m, so a
    /// tool at 0.1008 m is 3.2 um behind it, not the 0.8 mm ahead of the held setpoint it reads as without the age.
    #[test]
    fn the_tool_error_is_against_the_plan_at_the_samples_time() {
        let ids = ["time", "setpoint_age", "axis.x.position", "axis.x.position_setpoint", "axis.x.velocity_setpoint"];
        let mut signals: Vec<SignalInfo> = ids.map(|id| SignalInfo::new(id, "k", "q", "m")).to_vec();
        signals.push(SignalInfo::new("axis.x.acceleration_setpoint", "k", "q", "m/s²"));
        let columns = vec![vec![0.0], vec![8e-4], vec![0.1008], vec![0.1], vec![1.0], vec![10.0]];
        let e = tool_error(&signals, &columns).unwrap();
        assert!((e.tangential[0] - 3.2e-6).abs() < 1e-12 && e.normal[0] < 1e-12, "{e:?}");
        let held = tool_error(&signals[..1].iter().chain(&signals[2..]).cloned().collect::<Vec<_>>(), &{
            let mut c = columns.clone();
            c.remove(1);
            c
        })
        .unwrap();
        assert!((held.tangential[0] + 8e-4).abs() < 1e-12, "{held:?}");
    }

    /// Samples every 0.25 ms, the setpoint set at every whole ms after the sample of that moment: it changes at the
    /// samples at 1.25 and 2.25 ms, so the cycle is 1 ms and the ages 0 (the start), 0.25, 0.5, 0.75, 1 ms, 0.25 ms, ...
    /// Sampled every ms, the setpoints change at every sample and each is a whole cycle old.
    #[test]
    fn the_setpoint_age_of_a_run_without_it_follows_from_its_timing() {
        let time: Vec<f64> = (0..13).map(|i| i as f64 * 2.5e-4).collect();
        let set = [0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0, 2.0, 2.0, 2.0, 2.0];
        let age = setpoint_age_of(&time, &[&set]);
        let by_hand = [0.0, 0.25, 0.5, 0.75, 1.0, 0.25, 0.5, 0.75, 1.0, 0.25, 0.5, 0.75, 1.0].map(|a| a * 1e-3);
        assert!(age.iter().zip(by_hand).all(|(a, b)| (a - b).abs() < 1e-15), "{age:?}");
        let coarse = setpoint_age_of(&[0.0, 1e-3, 2e-3], &[&[0.0, 1.0, 2.0]]);
        assert!(coarse.iter().zip([0.0, 1e-3, 1e-3]).all(|(a, b)| (a - b).abs() < 1e-15), "{coarse:?}");
        assert_eq!(setpoint_age_of(&[0.0], &[&[0.0]]), [0.0]);
    }

    /// The drawn line read at a speed, straight between its points.
    fn drawn(line: &[[f64; 2]], speed: f64) -> f64 {
        let i = line.windows(2).position(|w| w[0][0] <= speed && speed <= w[1][0]).unwrap();
        let ([a, ta], [b, tb]) = (line[i], line[i + 1]);
        ta + (tb - ta) * (speed - a) / (b - a)
    }

    /// S1 from k_t I_0 = 0.45 * 4 = 1.8 N m at standstill to 1.2 N m at the rated 100 rad/s: at 150 rad/s the line has
    /// 1.8 - 0.6 * 1.5 = 0.9 N m (the verdict's `s1_torque`), standstill 1.8, both directions; at 300 rad/s it reaches
    /// nothing and stays there (a corner of the drawn line, not a line through it below 0).
    #[test]
    fn the_s1_line_runs_from_the_static_torque_to_the_rated_one_and_on() {
        let p = DriveParams { kt: 0.45, static_torque: 1.8, rated_torque: 1.2, rated_speed: 100.0, ..drive() };
        let c = torque_speed(&p, 300.0);
        let top = c.s1[0].last().unwrap()[0];
        assert!((drawn(&c.s1[0], 0.0) - 1.8).abs() < 1e-12 && (drawn(&c.s1[1], 0.0) + 1.8).abs() < 1e-12);
        assert!((drawn(&c.s1[0], 150.0) - 0.9).abs() < 1e-9 && (drawn(&c.s1[0], -150.0) - 0.9).abs() < 1e-9);
        for w in [250.0, 300.0, 0.5 * (300.0 + top), top].into_iter().filter(|w| *w <= top) {
            assert!((drawn(&c.s1[0], w) - p.s1_torque(w).unwrap()).abs() < 1e-9, "{w}: {:?}", c.s1[0]);
        }
    }

    /// The housing's rise of 30 K against `ratings.housing_max_rise_k` = 60 K is 0.5 of it, the winding's 80 K against its
    /// rated 100 K 0.8; without the key the housing is held against the winding's 100 K, 0.3, as before.
    #[test]
    fn the_housing_is_held_against_its_own_highest_rise() {
        let signals = ["winding_temperature", "housing_temperature"]
            .map(|q| SignalInfo::new(format!("motor.x.{q}"), "", "", "K"))
            .to_vec();
        let columns = vec![vec![80.0], vec![30.0]];
        let nodes = Some(crate::drive::ThermalNodes { winding_share: 0.25, winding_time_constant: 60.0 });
        let p =
            DriveParams { heating: true, thermal_nodes: nodes, rated_rise: 100.0, housing_max_rise: 60.0, ..drive() };
        let shares = |p: &DriveParams| utilisation(p, &signals, &columns, "x");
        assert_eq!(shares(&p), [("charts-winding", vec![0.8]), ("charts-housing", vec![0.5])]);
        assert_eq!(shares(&DriveParams { housing_max_rise: 100.0, ..p })[1], ("charts-housing", vec![0.3]));
    }

    /// A printed S1 curve, (0, 2.0), (50, 1.5), (150, 0.5) N m: the drawn line passes through each of its points both
    /// ways (between them straight, as `s1_interpolated` reads it: at 100 rad/s 1.0 N m) and holds the last torque beyond,
    /// up to the chart's top (220 rad/s for this drive).
    #[test]
    fn the_chart_draws_a_printed_s1_curve_through_its_points() {
        let p = DriveParams { s1_curve: vec![[0.0, 2.0], [50.0, 1.5], [150.0, 0.5]], ..drive() };
        let c = torque_speed(&p, 300.0);
        let top = c.s1[0].last().unwrap()[0];
        assert!(top > 150.0, "{top}");
        for (w, t) in [(0.0, 2.0), (50.0, 1.5), (100.0, 1.0), (150.0, 0.5), (top, 0.5)] {
            assert!((drawn(&c.s1[0], w) - t).abs() < 1e-12 && (drawn(&c.s1[0], -w) - t).abs() < 1e-12, "{w}: {c:?}");
            assert!((drawn(&c.s1[1], w) + t).abs() < 1e-12, "{w}");
        }
    }

    /// With effects.iron_loss off the drive's stall current is the rated one (2 A, `stall_current`), but the config's
    /// `motor.stall_current_a` (4 A) still sets the verdict's static torque 0.45 * 4 = 1.8 N m: the chart draws that, 1.8 N m
    /// at standstill and 1.2 N m at the rated speed, not a flat 1.2 N m. Without a stall current (and no printed curve) the
    /// verdict has no S1 torque (`analysis::s1_torque` is `None`), and the chart draws no S1 line: it drew a flat 1.2 N m.
    #[test]
    fn the_s1_line_takes_the_static_torque_from_the_stall_current_key_without_iron_loss() {
        let p = DriveParams {
            kt: 0.45,
            stall_current: 2.0,
            static_torque: 1.8,
            rated_torque: 1.2,
            rated_speed: 100.0,
            ..drive()
        };
        assert!(p.s1_torque(0.0) == Some(1.8) && (p.s1_torque(-100.0).unwrap() - 1.2).abs() < 1e-12);
        let c = torque_speed(&p, 300.0);
        assert!((drawn(&c.s1[0], 0.0) - 1.8).abs() < 1e-12);
        let none = DriveParams { static_torque: 0.0, ..p };
        assert!(none.s1_torque(0.0).is_none() && none.s1_torque(150.0).is_none());
        let c = torque_speed(&none, 300.0);
        assert!(c.s1[0].is_empty() && c.s1[1].is_empty(), "{:?}", c.s1);
    }

    /// 300 samples (not a power of two) of a sine of 0.3 on a bin of the padded 512: the whole run is used, so the
    /// spectrum has 257 bins and the amplitude near the bin is 0.3 within the leakage of the zero padding.
    #[test]
    fn the_spectrum_pads_to_the_next_power_of_two_and_keeps_the_amplitude() {
        let (dt, hz) = (1e-3, 100.0);
        let values: Vec<f64> = (0..300).map(|i| 0.3 * (std::f64::consts::TAU * hz * i as f64 * dt).sin()).collect();
        let s = spectrum(&values, dt);
        assert_eq!(s.len(), 257);
        let top = s.iter().max_by(|a, b| a[1].total_cmp(&b[1])).unwrap();
        assert!((top[0] - hz).abs() < 4.0 && (top[1] - 0.3).abs() < 0.03, "{top:?}");
    }

    /// A sine of 0.3 on bin 50 of 1024 samples 1 ms apart, 48.828 Hz, plus an offset: the spectrum's highest bin is
    /// bin 50 at 50 / 1.024 s, with the amplitude 0.3 (Hann, scaled by 2 / the window's sum).
    #[test]
    fn the_spectrum_of_a_pure_sine_lands_at_its_bin() {
        let (n, dt, k) = (1024, 1e-3, 50.0);
        let hz = k / (n as f64 * dt);
        let values: Vec<f64> =
            (0..n).map(|i| 2.0 + 0.3 * (std::f64::consts::TAU * hz * i as f64 * dt + 0.4).sin()).collect();
        let s = spectrum(&values, dt);
        assert_eq!(s.len(), n / 2 + 1);
        let top = s.iter().enumerate().max_by(|a, b| a.1[1].total_cmp(&b.1[1])).unwrap();
        assert_eq!(top.0, 50);
        assert!((top.1[0] - 48.828125).abs() < 1e-9 && (top.1[1] - 0.3).abs() < 1e-9, "{:?}", top.1);
        // The spectrogram's frames see the same bin: frames of 256 give bins 4 times wider, so bin 12.5, between 12 and 13.
        let g = spectrogram(&values, dt, 0.0, 256);
        assert_eq!((g.frames.len(), g.bin_hz), (7, 1.0 / 0.256));
        let peak = g.frames[3].iter().enumerate().max_by(|a, b| a.1.total_cmp(b.1)).unwrap().0;
        assert!(peak == 12 || peak == 13);
    }

    /// Parts 1, -0.5 and 2 N m stack to 1, 0.5 and 2.5: the last is the sum.
    #[test]
    fn stacked_parts_end_at_their_sum() {
        let parts: [&[f64]; 3] = [&[1.0, 0.0], &[-0.5, 1.0], &[2.0, -1.0]];
        assert_eq!(stack(&parts), vec![vec![1.0, 0.0], vec![0.5, 1.0], vec![2.5, 0.0]]);
    }

    /// At 150 rad/s the peak fades linearly from 10 N m at 100 rad/s to none at 200 rad/s: 5 N m available, so 2.5 N m
    /// uses half of it. Braking at that speed the full 10 N m is there: -2.5 N m uses a quarter. A drive limited to
    /// 4 A (4 N m) leaves 4 N m: 2.5 / 4 = 0.625.
    #[test]
    fn the_utilisation_is_the_torque_over_what_is_available_at_that_speed() {
        let p = drive();
        assert_eq!(available_torque(&p, 150.0, 2.5), 5.0);
        assert_eq!(torque_utilisation(&p, 150.0, 2.5), 0.5);
        assert_eq!(torque_utilisation(&p, 150.0, -2.5), 0.25);
        let limited = DriveParams { drive_max_current: 4.0, ..p };
        assert_eq!(torque_utilisation(&limited, 150.0, 2.5), 0.625);
        assert_eq!(current_limit(&limited), 4.0);
        assert_eq!(torque_speed(&limited, 300.0).current_limit, Some(4.0));
    }

    /// Values 0, 1, 1, 2, 4 in 4 bins from 0 to 4: one each in [0, 1) and [2, 3), two in [1, 2), the top one in the last.
    #[test]
    fn a_histogram_counts_each_value_once() {
        let h = histogram(&[0.0, 1.0, 1.0, 2.0, 4.0], 4);
        assert_eq!(h.iter().map(|b| b.2).collect::<Vec<_>>(), vec![1, 2, 1, 1]);
        assert_eq!((h[0].0, h[3].1), (0.0, 4.0));
    }
}
