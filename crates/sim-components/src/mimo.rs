//! The stability of all motors' loops together. `analysis::velocity_loop_margins` changes one loop at a time and leaves
//! the others as they are; where the motors are coupled (two motors at one belt, the arms of a parallel robot) each may
//! have a good margin alone and the machine still none for a small change of all of them at once.
//!
//! Measured as the single loops are, on the closed loop with every velocity and position loop in it: a sine torque at
//! motor j, and the torque that reaches every motor. Those are column j of the sensitivity S(jw) = (I + L)^-1, L the
//! matrix of the open loops at the motors' torques, so one run per motor and frequency gives the whole matrix: what the
//! single loops' margins cost. From S follow L = S^-1 - I and T = I - S, and
//! - the largest singular values of S and T, in shares of each motor's rated torque: how much a torque disturbance on
//!   all motors together is amplified;
//! - the disk margin a for changes of all loops at the same time, each of its own (P. Seiler, A. Packard, P. Gahinet, "An
//!   Introduction to Disk Margins", IEEE Control Systems Magazine 40(5), 2020, arXiv 2003.04771): 1/a is the largest
//!   structured singular value of S - I/2 over the frequencies, here by its upper bound, the least largest singular value
//!   over diagonal scalings (exact up to three motors, on the safe side beyond). Every loop may then change by a gain from
//!   (2 - a)/(2 + a) to (2 + a)/(2 - a) at once, or by a phase of 2 atan(a/2);
//! - the eigenvalues of L over the frequency (the characteristic loci of the generalised Nyquist criterion, A. G. J.
//!   MacFarlane and I. Postlethwaite, 1977): the machine is stable when they together do not encircle -1. Each is read
//!   as a single loop's response (`analysis::loop_margins`); its gain margin is by how much all gains may rise together.
//!   That counts right for servo loops: with an integrator each, and no undamped resonance in the open loops.

use crate::analysis::{
    LoopMargins, LoopPoint, REFINE_ROUNDS, at_pose, check_frequencies, loop_amplitude, loop_frequencies, loop_margins,
    loop_steps, lossless, margin_payloads, margin_poses, on_all_cores, refinement, settled,
};
use crate::finding::{Finding, Findings};
use crate::linear::solve;
use crate::report::Plot;
use crate::shapes::{abs, div, mul, sub};
use sim_core::{Config, ConfigError, MachineEntry};

type C = [f64; 2];
/// Rows of a square matrix.
pub type Matrix = Vec<Vec<C>>;

fn add(a: C, b: C) -> C {
    [a[0] + b[0], a[1] + b[1]]
}

fn conj(a: C) -> C {
    [a[0], -a[1]]
}

fn identity(n: usize) -> Matrix {
    (0..n).map(|i| (0..n).map(|j| [f64::from(i == j), 0.0]).collect()).collect()
}

fn zip(a: &Matrix, b: &Matrix, of: impl Fn(C, C) -> C) -> Matrix {
    a.iter().zip(b).map(|(a, b)| a.iter().zip(b).map(|(a, b)| of(*a, *b)).collect()).collect()
}

fn inverse(a: &Matrix) -> Option<Matrix> {
    let unit = identity(a.len());
    solve(a.iter().zip(unit).map(|(row, unit)| row.iter().copied().chain(unit).collect()).collect())
}

/// The eigenvalues of a small complex matrix: QR steps with Wilkinson's shift, by Givens rotations, the last row and
/// column taken off once the row's other entries are gone.
pub fn eigenvalues(a: &Matrix) -> Vec<C> {
    let mut a = a.clone();
    let mut found = Vec::new();
    let mut steps = 0;
    while let Some(m) = a.len().checked_sub(1) {
        let size: f64 = a.iter().flatten().map(|x| abs(*x)).fold(0.0, f64::max);
        let left: f64 = a[m][..m].iter().map(|x| abs(*x)).sum();
        // A matrix with a number that is none has no eigenvalues to find.
        if m == 0 || !(left > 1e-14 * size) || steps == 500 {
            found.push(a[m][m]);
            a.pop();
            a.iter_mut().for_each(|row| _ = row.pop());
            steps = 0;
            continue;
        }
        steps += 1;
        // The eigenvalue of the last 2 x 2 block nearer to its corner; now and then another, for a matrix that cycles.
        let (p, q, r, s) = (a[m - 1][m - 1], a[m - 1][m], a[m][m - 1], a[m][m]);
        let half = [(p[0] - s[0]) / 2.0, (p[1] - s[1]) / 2.0];
        let root = sqrt(add(mul(half, half), mul(q, r)));
        let near = if abs(add(half, root)) < abs(sub(half, root)) { add(half, root) } else { sub(half, root) };
        let shift = if steps % 11 == 0 { [s[0] + left, s[1]] } else { add(s, near) };
        (0..=m).for_each(|i| a[i][i] = sub(a[i][i], shift));
        let mut turns = Vec::new();
        for j in 0..m {
            for i in j + 1..=m {
                let (x, y) = (a[j][j], a[i][j]);
                let n = abs(x).hypot(abs(y));
                if abs(y) == 0.0 {
                    continue;
                }
                let (c, d) = ([x[0] / n, x[1] / n], [y[0] / n, y[1] / n]);
                for k in 0..=m {
                    let (u, v) = (a[j][k], a[i][k]);
                    a[j][k] = add(mul(conj(c), u), mul(conj(d), v));
                    a[i][k] = sub(mul(c, v), mul(d, u));
                }
                turns.push((j, i, c, d));
            }
        }
        for (j, i, c, d) in turns {
            for row in &mut a {
                let (u, v) = (row[j], row[i]);
                row[j] = add(mul(u, c), mul(v, d));
                row[i] = sub(mul(v, conj(c)), mul(u, conj(d)));
            }
        }
        (0..=m).for_each(|i| a[i][i] = add(a[i][i], shift));
    }
    found
}

fn sqrt(a: C) -> C {
    let (r, half) = (abs(a).sqrt(), a[1].atan2(a[0]) / 2.0);
    [r * half.cos(), r * half.sin()]
}

/// The largest singular value: the root of the largest eigenvalue of A^H A.
pub fn largest_singular(a: &Matrix) -> f64 {
    let n = a.len();
    let square: Matrix = (0..n)
        .map(|i| (0..n).map(|j| (0..n).fold([0.0; 2], |sum, k| add(sum, mul(conj(a[k][i]), a[k][j])))).collect())
        .collect();
    eigenvalues(&square).iter().map(|x| x[0]).fold(0.0, f64::max).sqrt()
}

/// An upper bound of the structured singular value for one complex change per loop: the largest singular value of
/// D A D^-1, the diagonal D balanced (Osborne) until each loop's row and column weigh the same, then improved entry by
/// entry. Never below the value itself, whatever D.
pub fn structured_singular(a: &Matrix) -> f64 {
    let n = a.len();
    let scaled =
        |d: &[f64]| -> Matrix { (0..n).map(|i| (0..n).map(|j| a[i][j].map(|x| x * d[i] / d[j])).collect()).collect() };
    let mut d = vec![1.0_f64; n];
    for _ in 0..50 {
        for i in 0..n {
            let others = || (0..n).filter(|j| *j != i);
            let row: f64 = others().map(|j| (abs(a[i][j]) * d[i] / d[j]).powi(2)).sum();
            let column: f64 = others().map(|j| (abs(a[j][i]) * d[j] / d[i]).powi(2)).sum();
            if row > 0.0 && column > 0.0 {
                d[i] *= (column / row).powf(0.25);
            }
        }
    }
    let mut best = largest_singular(&scaled(&d)).min(largest_singular(a));
    let mut step = 1.2_f64;
    while step > 1.0005 {
        let mut better = false;
        for i in 1..n {
            for factor in [step, 1.0 / step] {
                let mut trial = d.clone();
                trial[i] *= factor;
                let value = largest_singular(&scaled(&trial));
                if value < best * (1.0 - 1e-9) {
                    (best, d, better) = (value, trial, true);
                }
            }
        }
        if !better {
            step = step.sqrt();
        }
    }
    best
}

/// What the measured sensitivity matrices say of all loops together.
#[derive(Debug, Clone, PartialEq)]
pub struct Together {
    /// Largest singular value of S over the frequencies, and where.
    pub sensitivity: (f64, f64),
    /// The same of T.
    pub complementary: (f64, f64),
    /// The disk margin, and the frequency that sets it.
    pub disk: (f64, f64),
    /// Per eigenvalue of L its margins, read as a single loop's.
    pub loci: Vec<LoopMargins>,
    /// The curves for a plot: frequency, largest singular values of S and T.
    pub curve: Vec<[f64; 3]>,
}

impl Together {
    /// Every gain may change at once by a factor from 1/g to g: g in dB.
    pub fn gain_db(&self) -> f64 {
        20.0 * ((2.0 + self.disk.0) / (2.0 - self.disk.0)).log10()
    }

    /// Every loop may lag or lead by this much more at once, degrees.
    pub fn phase_deg(&self) -> f64 {
        2.0 * (self.disk.0 / 2.0).atan().to_degrees()
    }

    pub fn stable(&self) -> bool {
        self.loci.iter().all(LoopMargins::stable)
    }

    /// The locus with the least gain margin.
    fn worst(&self) -> Option<&LoopMargins> {
        self.loci.iter().min_by(|a, b| a.gain_margin_db.total_cmp(&b.gain_margin_db))
    }

    /// From S over the frequency, in frequency order; `None` for a point that is no measurement, which leaves the loci
    /// without margins, as a single loop's (`LoopMargins::valid`).
    pub fn of(points: &[(f64, Option<Matrix>)]) -> Self {
        let valid: Vec<(f64, &Matrix)> = points.iter().filter_map(|(f, s)| Some((*f, s.as_ref()?))).collect();
        let half = |x: C| [x[0] / 2.0, x[1] / 2.0];
        let mut out = Together {
            sensitivity: (0.0, 0.0),
            complementary: (0.0, 0.0),
            disk: (0.0, 0.0),
            loci: vec![],
            curve: vec![],
        };
        let mut structured = (0.0, 0.0);
        for &(f, s) in &valid {
            let unit = identity(s.len());
            let (hs, ht) = (largest_singular(s), largest_singular(&zip(&unit, s, sub)));
            let m = structured_singular(&zip(s, &unit, |s, i| sub(s, half(i))));
            out.curve.push([f, hs, ht]);
            for (peak, value) in [(&mut out.sensitivity, hs), (&mut out.complementary, ht), (&mut structured, m)] {
                if value > peak.0 {
                    *peak = (value, f);
                }
            }
        }
        out.disk = (if structured.0 > 0.0 { 1.0 / structured.0 } else { f64::NAN }, structured.1);
        let mut curves: Vec<Vec<LoopPoint>> = loci(&valid)
            .into_iter()
            .map(|curve| {
                let point = |(frequency, l): (f64, C)| LoopPoint {
                    frequency,
                    re: l[0],
                    im: l[1],
                    sensitivity: 1.0 / abs(add(l, [1.0, 0.0])),
                    plant: [f64::NAN; 2],
                };
                curve.into_iter().map(point).collect()
            })
            .collect();
        if let Some((f, _)) = points.iter().find(|(_, s)| s.is_none()) {
            let none = [f64::NAN; 2];
            let gap = LoopPoint { frequency: *f, re: none[0], im: none[1], sensitivity: none[0], plant: none };
            curves.push(vec![gap]);
        }
        out.loci = curves.iter().map(|c| loop_margins(c)).collect();
        out
    }
}

/// The eigenvalues of L = S^-1 - I over the frequency, each followed from point to point to the one nearest to it, as
/// seen from -1 in shares of its distance (a gain far over 1 changes by much, one near -1 by little).
fn loci(points: &[(f64, &Matrix)]) -> Vec<Vec<(f64, C)>> {
    let mut out: Vec<Vec<(f64, C)>> = Vec::new();
    for &(f, s) in points {
        let Some(inverse) = inverse(s) else { continue };
        let mut now: Vec<C> = eigenvalues(&inverse).into_iter().map(|x| sub(x, [1.0, 0.0])).collect();
        if out.is_empty() {
            out = now.into_iter().map(|l| vec![(f, l)]).collect();
            continue;
        }
        // The closest pair first, then the closest of those left.
        let mut open: Vec<usize> = (0..out.len()).collect();
        while !open.is_empty() && !now.is_empty() {
            let far = |i: usize, l: &C| {
                let was = out[i].last().expect("a point each").1;
                let ratio = div(add(*l, [1.0, 0.0]), add(was, [1.0, 0.0]));
                abs(sub(ratio, [1.0, 0.0])).min(abs(sub(div([1.0, 0.0], ratio), [1.0, 0.0])))
            };
            let pairs =
                open.iter().enumerate().flat_map(|(a, &i)| now.iter().enumerate().map(move |(b, l)| (a, i, b, *l)));
            let Some((a, i, b, l)) = pairs.min_by(|x, y| far(x.1, &x.3).total_cmp(&far(y.1, &y.3))) else { break };
            out[i].push((f, l));
            open.remove(a);
            now.remove(b);
        }
    }
    out
}

/// Column `motor` of S at `frequency`: what reaches every motor per injected share of the rated torque, in shares of each
/// one's own; `None` where that is no measurement of the linear loops (`analysis::loop_point`'s own two checks: a torque
/// limit was reached, or a loop moved on its own).
fn column(
    sim: &mut crate::Sim,
    motor: usize,
    frequency: f64,
    amplitudes: &[f64],
) -> Result<Option<Vec<C>>, ConfigError> {
    sim.control.unrounded_encoders();
    let motors = amplitudes.len();
    let every = (sim.control.drive_params().velocity_cycle / sim.dt).round() as u64;
    let (omega, t0) = (std::f64::consts::TAU * frequency, sim.time());
    let (settle, measure) = loop_steps(frequency, sim.dt);
    let (mut pos, mut speed) = (vec![0.0; motors], vec![0.0; motors]);
    let mut seen: Vec<(f64, f64, Vec<f64>)> = Vec::new();
    let mut limited = false;
    for step in 0..settle + measure {
        let due = sim.step.is_multiple_of(every);
        let (s, c) = (omega * (sim.time() - t0)).sin_cos();
        if due {
            sim.control.drives[motor].torque_injection = amplitudes[motor] * s;
        }
        sim.step();
        if due {
            sim.machine.motor_state(&sim.state, &mut pos, &mut speed);
            let reached: Vec<f64> = (0..motors)
                .map(|i| {
                    let (p, drive) = (sim.control.drive_params_of(i), &sim.control.drives[i]);
                    let (low, high) = p.torque_range_at(speed[i], drive.max_voltage(p));
                    let e = drive.torque_demand + drive.torque_injection;
                    limited |= !(low < e && e < high);
                    e / amplitudes[i]
                })
                .collect();
            if step >= settle {
                seen.push((s, c, reached));
            }
        }
    }
    sim.check()?;
    let n = seen.len() as f64;
    let mut out = Vec::new();
    for i in 0..motors {
        let sum = |of: &dyn Fn(f64, f64, f64) -> f64| seen.iter().map(|(s, c, e)| of(*s, *c, e[i])).sum::<f64>();
        let e = [2.0 * sum(&|s, _, x| x * s) / n, 2.0 * sum(&|_, c, x| x * c) / n];
        let mean = sum(&|_, _, x| x) / n;
        let rest = (sum(&|s, c, x| (x - mean - e[0] * s - e[1] * c).powi(2)) / n).sqrt();
        limited |= !(rest < 1.0);
        out.push(e);
    }
    Ok((!limited).then_some(out))
}

/// The stability of all loops together at each pose the loops are judged at (`analysis::margin_poses`, in the payload
/// state the cycle has there): the pose and what was found.
pub fn margins(entry: &MachineEntry, cfg: &Config) -> Result<Vec<(Vec<f64>, bool, Together)>, ConfigError> {
    let cfg = &crate::catalog::resolve(entry, cfg)?;
    let machine = (entry.build)(cfg)?;
    let ids: Vec<&str> = machine.motors().iter().map(|m| m.id).collect();
    let amplitudes = ids.iter().map(|id| loop_amplitude(entry, cfg, id)).collect::<Result<Vec<_>, _>>()?;
    let band = loop_frequencies(cfg)?;
    let (lowest, highest) = (band[0], band[band.len() - 1]);
    let spacing = band[1] / band[0];
    let mut out = Vec::new();
    for (pose, payload) in margin_poses(cfg)?.into_iter().zip(margin_payloads(cfg)?) {
        let at = lossless(&at_pose(cfg, &pose, payload)?)?;
        let start = settled(entry, &at, 0)?.0.snapshot();
        let measure = |frequencies: &[f64]| -> Result<Vec<(f64, Option<Matrix>)>, ConfigError> {
            check_frequencies(frequencies)?;
            let motors = ids.len();
            let columns = on_all_cores(frequencies.len() * motors, |job| {
                let mut sim = crate::Sim::new(entry, &at)?;
                sim.restore(&start)?;
                column(&mut sim, job % motors, frequencies[job / motors], &amplitudes)
            });
            let columns = columns.into_iter().collect::<Result<Vec<_>, _>>()?;
            let matrix = |columns: &[Option<Vec<C>>]| -> Option<Matrix> {
                let columns = columns.iter().cloned().collect::<Option<Vec<Vec<C>>>>()?;
                Some((0..motors).map(|i| (0..motors).map(|j| columns[j][i]).collect()).collect())
            };
            Ok(frequencies.iter().copied().zip(columns.chunks(motors).map(matrix)).collect())
        };
        let modes = crate::all_modes(&at, (entry.build)(&at)?.as_ref(), &pose)?;
        let own = modes.iter().map(|m| m.hz).filter(|f| (lowest..=highest).contains(f));
        let mut points = measure(&band.iter().copied().chain(own).collect::<Vec<_>>())?;
        let sort = |points: &mut Vec<(f64, Option<Matrix>)>| points.sort_by(|a, b| a.0.total_cmp(&b.0));
        sort(&mut points);
        // Down to where every eigenvalue of L is over 1, as a single loop is followed.
        let mut low = lowest;
        while low / spacing >= crate::analysis::LOOP_FLOOR_HZ
            && points[0].1.as_ref().is_some_and(|s| loci(&[(low, s)]).iter().any(|l| abs(l[0].1) < 1.0))
        {
            low /= spacing;
            points.insert(0, measure(&[low])?.remove(0));
        }
        // More points where an eigenvalue or a singular value changes fast, and beside each peak.
        for _ in 0..REFINE_ROUNDS {
            let valid: Vec<(f64, &Matrix)> = points.iter().filter_map(|(f, s)| Some((*f, s.as_ref()?))).collect();
            let mut more: Vec<f64> = loci(&valid).iter().flat_map(|l| refinement(l)).collect();
            let found = Together::of(&points);
            for k in [1, 2] {
                more.extend(refinement(&found.curve.iter().map(|c| (c[0], [c[k], 0.0])).collect::<Vec<_>>()));
            }
            for peak in [found.sensitivity.1, found.complementary.1, found.disk.1] {
                let Some(i) = valid.iter().position(|(f, _)| *f == peak) else { continue };
                for (a, b) in [(i.wrapping_sub(1), i), (i, i + 1)] {
                    // 2 % of a frequency: a peak of a loop with a sensitivity of 3 is some 30 % wide.
                    if let (Some(a), Some(b)) = (valid.get(a), valid.get(b))
                        && b.0 / a.0 > 1.02
                    {
                        more.push((a.0 * b.0).sqrt());
                    }
                }
            }
            more.sort_by(f64::total_cmp);
            more.dedup();
            if more.is_empty() {
                break;
            }
            points.extend(measure(&more)?);
            sort(&mut points);
        }
        out.push((pose, payload, Together::of(&points)));
    }
    Ok(out)
}

/// `margins` as rows, one block per pose, with the curves of the worst; judged by the loci (stable or not) and, where
/// `ratings.min_disk_margin` asks for one, by the disk margin.
pub fn study(entry: &MachineEntry, cfg: &Config) -> Result<Findings, ConfigError> {
    let asked = match cfg.get("ratings.min_disk_margin") {
        Ok(_) => Some(cfg.positive("ratings.min_disk_margin")?),
        Err(_) => None,
    };
    let mut out = Findings::new("mimo-title");
    let poses = margins(entry, cfg)?;
    for (pose, payload, m) in &poses {
        let place = pose.iter().map(f64::to_string).collect::<Vec<_>>().join(" ");
        let of = format!("[{place}]{}", if *payload { "" } else { " effects.payload=false" });
        let mut row = |finding: Finding| out.rows.push(finding);
        row(Finding::new("mimo_stable", &of, f64::from(m.stable()), "").at_least(1.0));
        let disk = Finding::new("mimo_disk_margin", &of, m.disk.0, "");
        row(asked.map_or(disk.clone(), |least| disk.at_least(least)));
        row(Finding::new("mimo_disk_frequency", &of, m.disk.1, "Hz"));
        row(Finding::new("mimo_gain_margin", &of, m.gain_db(), "dB"));
        row(Finding::new("mimo_phase_margin", &of, m.phase_deg(), "deg"));
        row(Finding::new("mimo_sensitivity_peak", &of, m.sensitivity.0, ""));
        row(Finding::new("mimo_sensitivity_frequency", &of, m.sensitivity.1, "Hz"));
        row(Finding::new("mimo_complementary_peak", &of, m.complementary.0, ""));
        row(Finding::new("mimo_complementary_frequency", &of, m.complementary.1, "Hz"));
        if let Some(worst) = m.worst() {
            row(Finding::new("mimo_common_gain_margin", &of, worst.gain_margin_db, "dB"));
        }
        let phase = m.loci.iter().map(|l| l.phase_margin_deg).filter(|p| p.is_finite()).min_by(f64::total_cmp);
        if let Some(phase) = phase {
            row(Finding::new("mimo_common_phase_margin", &of, phase, "deg"));
        }
    }
    if asked.is_none() {
        out.note("mimo-note-no-target", "");
    }
    out.note("mimo-note-linear", "");
    if let Some((_, _, m)) = poses.iter().min_by(|a, b| a.2.disk.0.total_cmp(&b.2.disk.0)) {
        let line = |k: usize| m.curve.iter().map(|c| [c[0].log10(), 20.0 * c[k].log10()]).collect::<Vec<_>>();
        out.plots.push(Plot {
            title: "mimo-plot".into(),
            x_label: "lg f [Hz]".into(),
            y_label: "[dB]".into(),
            series: vec![("mimo-plot-s".into(), line(1), false), ("mimo-plot-t".into(), line(2), false)],
        });
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::log_spaced;

    fn scale(a: C, by: f64) -> C {
        [a[0] * by, a[1] * by]
    }

    /// Triangular: the eigenvalues are the diagonal. A turned one, [[1, a], [-a, 1]]: 1 +- a j, both of size sqrt(1 + a^2),
    /// which is its largest singular value (a normal matrix).
    #[test]
    fn eigenvalues_and_singular_values_of_matrices_known_by_hand() {
        let a = vec![
            vec![[1.0, 2.0], [5.0, 0.0], [0.0, 3.0]],
            vec![[0.0, 0.0], [-3.0, 0.5], [7.0, 0.0]],
            vec![[0.0, 0.0], [0.0, 0.0], [1.0, 2.0]],
        ];
        // The same after a change of basis: X A X^-1.
        let x = vec![
            vec![[1.0, 0.0], [2.0, 1.0], [0.0, 0.0]],
            vec![[0.0, 1.0], [1.0, 0.0], [1.0, 0.0]],
            vec![[3.0, 0.0], [0.0, 0.0], [1.0, -1.0]],
        ];
        let product = |a: &Matrix, b: &Matrix| -> Matrix {
            (0..3)
                .map(|i| (0..3).map(|j| (0..3).fold([0.0; 2], |s, k| add(s, mul(a[i][k], b[k][j])))).collect())
                .collect()
        };
        let mut found = eigenvalues(&product(&product(&x, &a), &inverse(&x).unwrap()));
        found.sort_by(|a, b| a[0].total_cmp(&b[0]));
        for (found, by_hand) in found.iter().zip([[-3.0, 0.5], [1.0, 2.0], [1.0, 2.0]]) {
            // The double one is found to the root of the rounding.
            assert!(abs(sub(*found, by_hand)) < 1e-5, "{found:?} {by_hand:?}");
        }
        let turned = vec![vec![[1.0, 0.0], [10.0, 0.0]], vec![[-10.0, 0.0], [1.0, 0.0]]];
        assert!((largest_singular(&turned) - 101.0_f64.sqrt()).abs() < 1e-9);
        // One loop acting on the other alone cannot make either unstable: the structured value is the diagonal's, 2,
        // however large the coupling.
        let one_way = vec![vec![[2.0, 0.0], [100.0, 0.0]], vec![[0.0, 0.0], [1.0, 0.0]]];
        assert!(largest_singular(&one_way) > 100.0 && structured_singular(&one_way) < 2.001);
        let strong = vec![vec![[2.0, 0.0], [1000.0, 0.0]], vec![[1e-6, 0.0], [1.0, 0.0]]];
        // By hand: balanced its off-diagonals are sqrt(1000 * 1e-6) = 0.0316, a change of 2 by some 0.0316^2 = 0.001.
        assert!((structured_singular(&strong) - 2.0).abs() < 2e-3, "{}", structured_singular(&strong));
    }

    /// The spinning satellite of Seiler, Packard and Gahinet's paper: G = 1/(s^2 + 100) [[s - 100, 10 (s + 1)], [-10 (s + 1),
    /// s - 100]] with K = I. Each loop alone is 1/s: any gain, 90 degrees. Together T = 1/(s + 1) [[1, 10], [-10, 1]], its
    /// largest singular value sqrt(101) = 10.05 at low frequency; and 1/a^2 is the largest of ((w/2 + 10)^2 + 1/4) /
    /// (1 + w^2), 100.499 at w = 0.0499: a = 0.09975 (the paper: 0.0997, gains 0.905 to 1.105).
    #[test]
    fn two_loops_each_with_a_perfect_margin_have_next_to_none_together() {
        let t = |w: f64| -> Matrix {
            let g = div([1.0, 0.0], [1.0, w]);
            vec![vec![g, scale(g, 10.0)], vec![scale(g, -10.0), g]]
        };
        let points: Vec<(f64, Option<Matrix>)> = log_spaced(1e-3, 1e3, 1201)
            .into_iter()
            .map(|w| (w / std::f64::consts::TAU, Some(zip(&identity(2), &t(w), sub))))
            .collect();
        let m = Together::of(&points);
        assert!((m.complementary.0 - 101.0_f64.sqrt()).abs() < 1e-3, "{:?}", m.complementary);
        assert!((m.disk.0 - 0.099751).abs() < 2e-5, "{:?}", m.disk);
        assert!((m.disk.1 * std::f64::consts::TAU - 0.0499).abs() < 1e-3, "{:?}", m.disk);
        // (2 + a)/(2 - a) = 1.1050, 0.867 dB; 2 atan(a/2) = 5.711 degrees.
        assert!((m.gain_db() - 0.867).abs() < 1e-3 && (m.phase_deg() - 5.711).abs() < 2e-3);
    }

    /// L = g / (s (1 + 0.01 s)) [[1, a], [-a, 1]]: each loop alone has 100 g / s (s + 100), stable at any gain. Together
    /// s^2 + 100 s + 100 g (1 +- j a) = 0, whose roots lie to the left while 100^2 * 100 g > (100 g a)^2: g a^2 < 100. With
    /// g = 100 that is a < 1; at a = 0.9 all gains may rise by 1 / 0.81, 1.830 dB.
    #[test]
    fn two_loops_that_turn_each_other_are_unstable_where_the_roots_are() {
        let of = |a: f64| {
            let points: Vec<(f64, Option<Matrix>)> = log_spaced(1.0, 1e4, 1601)
                .into_iter()
                .map(|w| {
                    let l = div([100.0, 0.0], mul([0.0, w], [1.0, 0.01 * w]));
                    let own = add([1.0, 0.0], l);
                    (w / std::f64::consts::TAU, inverse(&vec![vec![own, scale(l, a)], vec![scale(l, -a), own]]))
                })
                .collect();
            Together::of(&points)
        };
        let m = of(0.9);
        assert!(m.stable() && (m.worst().unwrap().gain_margin_db - 1.830).abs() < 0.01, "{:?}", m.loci);
        assert!(m.gain_db() < 1.830);
        assert!(!of(1.1).stable());
    }

    /// L = g / (s (1 + 0.01 s)) [[1, 1/2], [1/2, 1]] with g = 100/s: its eigenvalues are 150 and 50 over the same. The
    /// first closes to a second-order loop of w0^2 = 15000, D = 1/(2 sqrt(150 * 0.01)) = 0.4082, whose T peaks at
    /// 1/(2 D sqrt(1 - D^2)) = 1.3416 at w0 sqrt(1 - 2 D^2) = 100 rad/s; its phase margin, with the crossover where
    /// w^2 (1 + (0.01 w)^2) = 150^2, w = 103.98: 90 - atan(1.0398) = 43.88 degrees. The matrix is symmetric, so the
    /// largest singular value is the largest eigenvalue's. A third lag of 0.01 s: the gain may rise until L is -1
    /// where the phase is -180, at w = 100: |L| = 150 / (100 * 2) = 0.75, 2.499 dB, and beyond that it is unstable.
    #[test]
    fn a_coupled_pair_has_the_margins_of_its_eigenvalues() {
        let of = |g: f64, lags: i32| {
            let points: Vec<(f64, Option<Matrix>)> = log_spaced(1.0, 1e4, 1601)
                .into_iter()
                .map(|w| {
                    let lag = (0..lags).fold([0.0, w], |all, _| mul(all, [1.0, 0.01 * w]));
                    let l = div([g, 0.0], lag);
                    let (own, cross) = (add([1.0, 0.0], l), scale(l, 0.5));
                    (w / std::f64::consts::TAU, inverse(&vec![vec![own, cross], vec![cross, own]]))
                })
                .collect();
            Together::of(&points)
        };
        let m = of(100.0, 1);
        assert!((m.complementary.0 - 1.3416).abs() < 1e-3, "{:?}", m.complementary);
        assert!((m.complementary.1 * std::f64::consts::TAU - 100.0).abs() < 1.0, "{:?}", m.complementary);
        let phase = m.loci.iter().map(|l| l.phase_margin_deg).fold(f64::INFINITY, f64::min);
        assert!((phase - 43.88).abs() < 0.02, "{phase}");
        let near = of(100.0, 2);
        assert!((near.worst().unwrap().gain_margin_db - 2.499).abs() < 0.01 && near.stable(), "{:?}", near.loci);
        // 134 a loop: 201 / 200, just beyond.
        assert!(!of(134.0, 2).stable());
    }
}
