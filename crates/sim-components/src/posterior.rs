//! What a recording says about uncertain values of a config, as probabilities (Bayes): each value starts anywhere in its
//! range with the same probability, the recording is replayed with many combinations, and those that come closer to it
//! are kept more often. What is left is a cloud of combinations, not one best value with an error: it shows a value
//! the recording cannot tell, two values it can only tell together, and how sure a verdict is (`predict`).
//!
//! - The likelihood is that of normal differences of unknown size: per channel (each motor's torque; the load ahead of
//!   its motor, where a scale at the load was recorded) ln L = -(n / 2) ln(sum of squares), the size integrated out with
//!   Jeffreys' prior. Neighbouring rows of a recording are not independent: n is the rows over their correlation
//!   length (`correlation_length`), else a thousand rows a second would make every value look certain.
//! - The sampler is the affine-invariant ensemble of Goodman & Weare 2010 ("Ensemble samplers with affine invariance",
//!   Comm. App. Math. Comp. Sci. 5, 65), the stretch move with a = 2, half of the walkers at a time as in Foreman-Mackey et
//!   al. 2013 (emcee). It needs no gradient, which the simulator does not have, and no step size.
//!
//! The probabilities hold for the machine as the config models it. What the model leaves out goes into the differences'
//! size and correlation, which widens the ranges, but can still pull a value.

use crate::analysis::{followed, on_all_cores, set_bounded};
use crate::sensitivity::{is_figure, run_points};
use crate::tolerances::quantile;
use crate::trace::{Trace, TraceError, replay, residuals};
use sim_core::testkit::Noise;
use sim_core::{Config, ConfigError, MachineEntry};

/// Goodman & Weare's stretch: z in [1/a, a].
const STRETCH: f64 = 2.0;

#[derive(Debug, Clone, Copy)]
pub struct Settings {
    /// Combinations carried along; even, more than twice the parameters.
    pub walkers: usize,
    /// Moves of each: a quarter to find the place, a quarter with the correlation length found there, half kept.
    pub steps: usize,
    pub seed: u64,
}

/// One value: its prior range and what the recording leaves of it (the middle 90 %).
#[derive(Debug, Clone, PartialEq)]
pub struct Row {
    pub parameter: String,
    pub config: f64,
    pub prior: (f64, f64),
    pub low: f64,
    pub median: f64,
    pub high: f64,
    /// 1 less the kept draws' standard deviation over the prior's: 0 where the recording says nothing about it.
    pub learned: f64,
}

#[derive(Debug, Clone)]
pub struct Posterior {
    pub rows: Vec<Row>,
    /// The kept combinations as shares of the prior ranges (0: low, 1: high).
    draws: Vec<Vec<f64>>,
    /// Independent draws the kept ones are worth, for the worst parameter.
    pub effective: f64,
    /// The share of moves taken; far below 0.2 the walkers hardly move.
    pub accepted: f64,
    /// Per channel the recording's rows and how many independent ones they are worth.
    pub channels: Vec<(usize, f64)>,
}

/// One result of the machine's cycle over the kept draws.
#[derive(Debug, Clone, PartialEq)]
pub struct Prediction {
    /// As in `sensitivity`: a verdict's margin or a figure.
    pub result: String,
    pub low: f64,
    pub median: f64,
    pub high: f64,
    /// For a verdict the share of the draws that hold its limit.
    pub holds: Option<f64>,
}

/// Rows a correlated series needs for one independent one: 1 + 2 sum of its autocorrelation, up to the first lag of five
/// times that length (Sokal's window). About zero, not about the mean: a steady difference is one observation.
fn correlation_length(x: &[f64]) -> f64 {
    let square: f64 = x.iter().map(|v| v * v).sum();
    if !(square > 0.0) {
        return 1.0;
    }
    let mut length = 1.0;
    for lag in 1..x.len() {
        length += 2.0 * x.iter().zip(&x[lag..]).map(|(a, b)| a * b).sum::<f64>() / square;
        if lag as f64 >= 5.0 * length {
            break;
        }
    }
    length.clamp(1.0, x.len() as f64)
}

/// A walker: its place and what was found there; None where nothing could be (outside the prior, a run that failed).
type Walker<E> = (Vec<f64>, Option<E>);

/// Moves every walker `steps` times. `found` gives what belongs to each place, `ln` its log probability, `visit` gets the
/// walkers after each step. Returns the share of moves taken.
fn ensemble<E: Clone>(
    walkers: &mut [Walker<E>],
    steps: usize,
    random: &mut Noise,
    found: &dyn Fn(&[Vec<f64>]) -> Vec<Option<E>>,
    ln: &dyn Fn(&E) -> f64,
    visit: &mut dyn FnMut(&[Walker<E>]),
) -> f64 {
    let half = walkers.len() / 2;
    let of = |e: &Option<E>| e.as_ref().map_or(f64::NEG_INFINITY, ln);
    let mut taken = 0usize;
    for _ in 0..steps {
        for (moved, still) in [(0, half), (half, 0)] {
            let mut stretch = Vec::with_capacity(half);
            let places: Vec<Vec<f64>> = (moved..moved + half)
                .map(|j| {
                    let other = still + ((random.uniform() * half as f64) as usize).min(half - 1);
                    let z = ((STRETCH - 1.0) * random.uniform() + 1.0).powi(2) / STRETCH;
                    stretch.push(z);
                    walkers[other].0.iter().zip(&walkers[j].0).map(|(o, x)| o + z * (x - o)).collect()
                })
                .collect();
            for (i, (place, e)) in places.iter().zip(found(&places)).enumerate() {
                let walker = &mut walkers[moved + i];
                let gain = (place.len() as f64 - 1.0) * stretch[i].ln() + of(&e) - of(&walker.1);
                // A walker nothing was found for takes any place that has something.
                if e.is_some() && (gain.is_nan() || random.uniform().ln() < gain) {
                    *walker = (place.clone(), e);
                    taken += 1;
                }
            }
        }
        visit(walkers);
    }
    taken as f64 / (steps * walkers.len()).max(1) as f64
}

fn ln_likelihood(squares: &[f64], independent: &[f64]) -> f64 {
    squares.iter().zip(independent).map(|(s, n)| -0.5 * n * s.max(f64::MIN_POSITIVE).ln()).sum()
}

/// The values of `parameters` (path, low, high) given the recording `trace`: `walkers` x `steps` replays on all processors.
pub fn study(
    entry: &MachineEntry,
    cfg: &Config,
    trace: &Trace,
    parameters: &[(String, f64, f64)],
    settings: Settings,
) -> Result<Posterior, TraceError> {
    let k = parameters.len();
    let Settings { walkers, steps, seed } = settings;
    let resolved = &crate::catalog::resolve(entry, cfg)?;
    let parameters = &followed(cfg, resolved, parameters);
    for (i, (path, low, high)) in parameters.iter().enumerate() {
        let twice = parameters[..i].iter().any(|(other, ..)| other == path);
        if twice || !(low < high && low.is_finite() && high.is_finite()) {
            return Err(ConfigError::Invalid(path.clone()).into());
        }
    }
    if k == 0 {
        return Err(ConfigError::Invalid("bounds".into()).into());
    }
    if steps < 8 || walkers % 2 != 0 || walkers <= 2 * k {
        return Err(ConfigError::Invalid("samples".into()).into());
    }
    let run = |u: Option<&[f64]>| -> Result<Vec<Vec<f64>>, TraceError> {
        let mut changed = resolved.clone();
        for ((path, low, high), u) in parameters.iter().zip(u.unwrap_or_default()) {
            set_bounded(&mut changed, path, low + (high - low) * u)?;
        }
        Ok(residuals(trace, &replay(entry, &changed, trace)?))
    };
    // The config as it stands has to replay; a combination that does not has no probability.
    let start = run(None)?;
    let squares = |r: &[Vec<f64>]| -> Option<Vec<f64>> {
        let sums: Vec<f64> = r.iter().map(|c| c.iter().map(|v| v * v).sum()).collect();
        sums.iter().all(|s: &f64| s.is_finite()).then_some(sums)
    };
    if start.iter().all(|c| c.is_empty()) || squares(&start).is_none() {
        return Err(TraceError { key: "error-trace-short", detail: String::new() });
    }
    let independent =
        |r: &[Vec<f64>]| -> Vec<f64> { r.iter().map(|c| c.len() as f64 / correlation_length(c)).collect() };
    let found = |places: &[Vec<f64>]| -> Vec<Option<Vec<f64>>> {
        let inside: Vec<usize> =
            (0..places.len()).filter(|&i| places[i].iter().all(|u| (0.0..=1.0).contains(u))).collect();
        let runs = on_all_cores(inside.len(), |i| run(Some(&places[inside[i]])).ok().and_then(|r| squares(&r)));
        let mut out = vec![None; places.len()];
        inside.into_iter().zip(runs).for_each(|(i, found)| out[i] = found);
        out
    };
    let mut random = Noise(seed);
    let places: Vec<Vec<f64>> = (0..walkers).map(|_| (0..k).map(|_| random.uniform()).collect()).collect();
    let mut at: Vec<Walker<Vec<f64>>> = places.iter().cloned().zip(found(&places)).collect();
    let mut n = independent(&start);
    for _ in 0..2 {
        ensemble(&mut at, steps / 4, &mut random, &found, &|s| ln_likelihood(s, &n), &mut |_| {});
        let best = at
            .iter()
            .filter_map(|(place, s)| Some((place, ln_likelihood(s.as_ref()?, &n))))
            .max_by(|a, b| a.1.total_cmp(&b.1))
            .ok_or_else(|| ConfigError::Invalid(parameters[0].0.clone()))?;
        n = independent(&run(Some(best.0))?);
    }
    let mut draws = Vec::with_capacity(walkers * steps / 2);
    // The walkers' mean per step and parameter: its correlation length says how many steps make a new cloud.
    let mut means = vec![Vec::new(); k];
    let accepted = ensemble(&mut at, steps / 2, &mut random, &found, &|s| ln_likelihood(s, &n), &mut |walkers| {
        draws.extend(walkers.iter().filter(|w| w.1.is_some()).map(|w| w.0.clone()));
        for (j, mean) in means.iter_mut().enumerate() {
            mean.push(walkers.iter().map(|w| w.0[j]).sum::<f64>() / walkers.len() as f64);
        }
    });
    let longest = means
        .iter()
        .map(|m| {
            let mean = m.iter().sum::<f64>() / m.len() as f64;
            correlation_length(&m.iter().map(|v| v - mean).collect::<Vec<_>>())
        })
        .fold(1.0, f64::max);
    let rows = parameters
        .iter()
        .enumerate()
        .map(|(j, (path, low, high))| {
            let mut u: Vec<f64> = draws.iter().map(|d| d[j]).collect();
            u.sort_by(f64::total_cmp);
            let at = |share: f64| low + (high - low) * quantile(&u, share);
            let mean = u.iter().sum::<f64>() / u.len() as f64;
            let deviation = (u.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / u.len() as f64).sqrt();
            Ok(Row {
                parameter: path.clone(),
                config: resolved.f64(path)?,
                prior: (*low, *high),
                low: at(0.05),
                median: at(0.5),
                high: at(0.95),
                // An even spread over [0, 1] has the deviation 1 / sqrt(12).
                learned: (1.0 - deviation * 12f64.sqrt()).max(0.0),
            })
        })
        .collect::<Result<_, ConfigError>>()?;
    let channels = start.iter().map(Vec::len).zip(n).collect();
    Ok(Posterior { rows, effective: draws.len() as f64 / longest, draws, accepted, channels })
}

impl Posterior {
    /// The kept combinations, in the parameters' units.
    pub fn draws(&self) -> impl Iterator<Item = Vec<f64>> + '_ {
        self.draws
            .iter()
            .map(|d| d.iter().zip(&self.rows).map(|(u, r)| r.prior.0 + (r.prior.1 - r.prior.0) * u).collect())
    }

    /// Pearson's correlation of two parameters over the kept draws. Near 1 or -1 the recording tells the two only
    /// together.
    pub fn correlation(&self, a: usize, b: usize) -> f64 {
        let n = self.draws.len() as f64;
        let mean = |j: usize| self.draws.iter().map(|d| d[j]).sum::<f64>() / n;
        let (ma, mb) = (mean(a), mean(b));
        let sum = |f: &dyn Fn(&[f64]) -> f64| self.draws.iter().map(|d| f(d)).sum::<f64>();
        let both = sum(&|d| (d[a] - ma) * (d[b] - mb));
        both / (sum(&|d| (d[a] - ma).powi(2)) * sum(&|d| (d[b] - mb).powi(2))).sqrt()
    }

    /// The machine's own cycle with `count` of the kept draws, evenly picked.
    pub fn predict(&self, entry: &MachineEntry, cfg: &Config, count: usize) -> Result<Vec<Prediction>, ConfigError> {
        let count = count.min(self.draws.len());
        if count == 0 {
            return Err(ConfigError::Invalid("samples".into()));
        }
        let points: Vec<Vec<f64>> = (0..count).map(|i| self.draws[i * self.draws.len() / count].clone()).collect();
        let bounds: Vec<_> = self.rows.iter().map(|r| (r.parameter.clone(), r.prior.0, r.prior.1)).collect();
        Ok(run_points(entry, &crate::catalog::resolve(entry, cfg)?, &bounds, &points)?
            .into_iter()
            .map(|(result, mut y)| {
                y.sort_by(f64::total_cmp);
                let holds = y.iter().filter(|v| **v >= 0.0).count() as f64 / y.len() as f64;
                Prediction {
                    low: quantile(&y, 0.05),
                    median: quantile(&y, 0.5),
                    high: quantile(&y, 0.95),
                    holds: (!is_figure(&result)).then_some(holds),
                    result,
                }
            })
            .collect())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// x' = 0.9 x + noise: the correlation is 0.9^lag, its length 1 + 2 * 0.9 / 0.1 = 19 rows. Independent rows: 1.
    #[test]
    fn a_correlated_series_is_worth_fewer_rows() {
        let mut noise = Noise(3);
        let white: Vec<f64> = (0..200_000).map(|_| noise.next()).collect();
        let mut x = 0.0;
        let red: Vec<f64> = white
            .iter()
            .map(|w| {
                x = 0.9 * x + w;
                x
            })
            .collect();
        assert!((correlation_length(&white) - 1.0).abs() < 0.05, "{}", correlation_length(&white));
        assert!((correlation_length(&red) - 19.0).abs() < 1.5, "{}", correlation_length(&red));
        // A steady difference is one observation, however many rows it has.
        assert_eq!(correlation_length(&[0.3; 50]), 50.0);
    }

    /// A normal cloud of deviations 0.01 and 0.1 with the correlation 0.8: exponent -(x² - 1.6 x y + y²) / (2 * 0.36) in
    /// units of the deviations. The sampler gives both deviations and the correlation back from walkers spread evenly.
    #[test]
    fn the_ensemble_samples_a_known_cloud() {
        let ln = |p: &Vec<f64>| {
            let (x, y) = ((p[0] - 0.4) / 0.01, (p[1] - 0.5) / 0.1);
            -(x * x - 1.6 * x * y + y * y) / 0.72
        };
        let found = |places: &[Vec<f64>]| places.iter().map(|p| Some(p.clone())).collect();
        let mut random = Noise(5);
        let mut at: Vec<Walker<Vec<f64>>> = (0..32)
            .map(|_| {
                let p = vec![random.uniform(), random.uniform()];
                (p.clone(), Some(p))
            })
            .collect();
        ensemble(&mut at, 500, &mut random, &found, &ln, &mut |_| {});
        let mut draws = Vec::new();
        let taken = ensemble(&mut at, 8000, &mut random, &found, &ln, &mut |w| {
            draws.extend(w.iter().map(|w| w.0.clone()));
        });
        assert!((0.5..0.9).contains(&taken), "{taken}");
        let n = draws.len() as f64;
        let mean = |f: &dyn Fn(&[f64]) -> f64| draws.iter().map(|d| f(d)).sum::<f64>() / n;
        let (mx, my) = (mean(&|d| d[0]), mean(&|d| d[1]));
        let (sx, sy) = (mean(&|d| (d[0] - mx).powi(2)).sqrt(), mean(&|d| (d[1] - my).powi(2)).sqrt());
        let rho = mean(&|d| (d[0] - mx) * (d[1] - my)) / (sx * sy);
        assert!((mx - 0.4).abs() < 1e-3 && (my - 0.5).abs() < 1e-2, "{mx} {my}");
        assert!((sx / 0.01 - 1.0).abs() < 0.05 && (sy / 0.1 - 1.0).abs() < 0.05, "{sx} {sy}");
        assert!((rho - 0.8).abs() < 0.02, "{rho}");
    }

    /// The mean of n = 20 independent rows with the sum of squares S about it: integrating the size out leaves
    /// (S + n m²)^(-n/2), Student's t with 19 degrees of freedom and the scale sqrt(S / (n (n - 1))). S = 19 and n = 20
    /// give the scale sqrt(1 / 20) = 0.22361 and the deviation 0.22361 sqrt(19 / 17) = 0.23639.
    #[test]
    fn the_unknown_size_of_the_differences_is_integrated_out() {
        let found = |places: &[Vec<f64>]| places.iter().map(|p| Some(vec![19.0 + 20.0 * p[0] * p[0]])).collect();
        let mut random = Noise(9);
        let mut at: Vec<Walker<Vec<f64>>> = (0..16)
            .map(|_| {
                let m = random.uniform() - 0.5;
                (vec![m], Some(vec![19.0 + 20.0 * m * m]))
            })
            .collect();
        let mut draws = Vec::new();
        ensemble(&mut at, 20_000, &mut random, &found, &|s| ln_likelihood(s, &[20.0]), &mut |w| {
            draws.extend(w.iter().map(|w| w.0[0]));
        });
        let deviation = (draws.iter().map(|m| m * m).sum::<f64>() / draws.len() as f64).sqrt();
        assert!((deviation / 0.23639 - 1.0).abs() < 0.03, "{deviation}");
    }
}
