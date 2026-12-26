//! First-order uncertainty propagation for cycle figures and signed reserves.
//! No distribution or standard deviation is inferred from a min/max range.
//! Each column is a response to one input standard deviation. Nonlinearity
//! and numerical scatter remain visible in the two finite differences.

use crate::analysis::{configured_cycle, on_all_cores, verdicts};
use sim_core::{Config, ConfigError, MachineEntry};
use std::collections::{BTreeMap, BTreeSet};

/// One output in its physical unit. Missing in any run means no estimate.
#[derive(Debug)]
pub struct Row {
    pub name: String,
    pub unit: String,
    pub nominal: Option<f64>,
    pub estimate: Option<Estimate>,
}

#[derive(Debug)]
pub struct Estimate {
    pub standard: f64,
    /// Per input in request order. The sign matters for correlated inputs.
    pub effect: Vec<f64>,
    /// Difference of standardised central slopes at sigma and sigma/2.
    pub change: Vec<f64>,
    /// Midpoint at +/- sigma minus the nominal result.
    pub curvature: Vec<f64>,
}

fn invalid() -> ConfigError {
    ConfigError::Invalid("correlation".into())
}

/// Validate the entire matrix. Three legal pairwise coefficients can still
/// describe an impossible joint distribution. Singular PSD matrices (e.g.
/// two inputs moving together exactly) are allowed.
fn factor(n: usize, pairs: &[(usize, usize, f64)]) -> Result<Vec<Vec<f64>>, ConfigError> {
    if !(1..=128).contains(&n) {
        return Err(invalid());
    }
    let mut l = vec![vec![0.0; n]; n];
    let mut seen = BTreeSet::new();
    for &(a, b, rho) in pairs {
        let (i, j) = (a.max(b), a.min(b));
        if i >= n || i == j || !(-1.0..=1.0).contains(&rho) || !seen.insert((i, j)) {
            return Err(invalid());
        }
        l[i][j] = rho;
    }
    let tol = 32. * n as f64 * f64::EPSILON;
    for i in 0..n {
        l[i][i] = 1.;
        for j in 0..=i {
            let v = l[i][j] - (0..j).map(|k| l[i][k] * l[j][k]).sum::<f64>();
            if !v.is_finite() {
                return Err(invalid());
            }
            l[i][j] = if i == j {
                if v < -tol {
                    return Err(invalid());
                }
                v.max(0.).sqrt()
            } else if l[j][j] == 0. {
                if v.abs() > tol {
                    return Err(invalid());
                }
                0.
            } else {
                v / l[j][j]
            };
        }
    }
    Ok(l)
}

fn propagate(y: &[f64], l: &[Vec<f64>]) -> Option<Estimate> {
    if y.len() != 1 + 4 * l.len() || !y.iter().all(|v| v.is_finite()) {
        return None;
    }
    let mut effect = Vec::new();
    let mut change = Vec::new();
    let mut curvature = Vec::new();
    for &[lo, hi, left, right] in y[1..].as_chunks::<4>().0 {
        effect.push(right - left);
        change.push((right - left) - (hi / 2. - lo / 2.));
        curvature.push(hi / 2. + lo / 2. - y[0]);
    }
    // sqrt(g R g^T) = ||L^T g||. hypot avoids squaring large terms.
    let standard = (0..l.len()).map(|j| (j..l.len()).map(|i| l[i][j] * effect[i]).sum::<f64>()).fold(0.0, f64::hypot);
    (standard.is_finite() && effect.iter().chain(&change).chain(&curvature).all(|v| v.is_finite()))
        .then_some(Estimate { standard, effect, change, curvature })
}

/// Nominal and 4 runs per continuous input. Only the provided inputs enter
/// the local uncertainty. Omitted pairwise correlations mean zero.
pub fn study(
    entry: &MachineEntry,
    cfg: &Config,
    inputs: &[(String, f64)],
    pairs: &[(usize, usize, f64)],
) -> Result<Vec<Row>, ConfigError> {
    let l = factor(inputs.len(), pairs)?;
    let cfg = &crate::catalog::resolve(entry, cfg)?;
    let mut names = BTreeSet::new();
    let mut points = vec![cfg.clone()];
    for (path, sigma) in inputs {
        let x = cfg.f64(path)?;
        if !names.insert(path)
            || !cfg.get(path)?.is_float()
            || !sigma.is_finite()
            || *sigma <= 0.
            || path.starts_with("bounds.")
            || path.starts_with("sim.")
        {
            return Err(ConfigError::Invalid(path.clone()));
        }
        let limits = format!("bounds.{path}");
        let domain = cfg.get(&limits).ok().map(|_| cfg.f64s(&limits)).transpose()?;
        for h in [-1., 1., -0.5, 0.5] {
            let v = x + h * sigma;
            if !v.is_finite() || v == x || domain.as_ref().is_some_and(|d| d.len() != 2 || !(d[0]..=d[1]).contains(&v))
            {
                return Err(ConfigError::Invalid(path.clone()));
            }
            let mut changed = cfg.clone();
            changed.set(path, v.into())?;
            points.push(changed);
        }
    }
    let runs = on_all_cores(points.len(), |i| {
        let cfg = &points[i];
        let machine = (entry.build)(cfg)?;
        let load = configured_cycle(entry, cfg)?;
        let mut rows = BTreeMap::new();
        let name = |id: &str, k: Option<usize>| match k {
            Some(m) => format!("{id}:{}", machine.motors()[m].id),
            None => id.to_owned(),
        };
        for (id, motor, value) in crate::numerics::figures(&load) {
            let unit = crate::numerics::figure_unit(id, motor.is_some_and(|m| machine.motor_linear(m)));
            rows.insert((name(id, motor), unit.to_owned()), value);
        }
        for v in verdicts(cfg, &load)? {
            let id = name(&format!("margin:{}", v.check), v.motor);
            let unit = crate::marks::unit(machine.as_ref(), &v);
            rows.insert((id, unit), crate::sensitivity::margin(&v));
        }
        Ok::<_, ConfigError>(rows)
    })
    .into_iter()
    .collect::<Result<Vec<_>, _>>()?;
    let keys: BTreeSet<_> = runs.iter().flat_map(|run| run.keys()).collect();
    Ok(keys
        .into_iter()
        .map(|key| {
            let y: Vec<_> = runs.iter().map(|run| run.get(key).copied().unwrap_or(f64::NAN)).collect();
            Row {
                name: key.0.clone(),
                unit: key.1.clone(),
                nominal: y[0].is_finite().then_some(y[0]),
                estimate: propagate(&y, &l),
            }
        })
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// y = 10 + x + 2z, sigma(x)=3 and sigma(z)=2. Variance equals
    /// 9+16+24 rho. At rho=-1 the opposing effects leave 1, at +1 they
    /// add to 7, at 0.5 the standard uncertainty is sqrt(37).
    #[test]
    fn signed_effects_and_singular_correlations() {
        let y = [10., 7., 13., 8.5, 11.5, 6., 14., 8., 12.];
        for rho in [-1., 0., 0.5, 1.] {
            let l = factor(2, &[(0, 1, rho)]).unwrap();
            let e = propagate(&y, &l).unwrap();
            assert!((e.standard - (25. + 24. * rho).sqrt()).abs() < 1e-12);
            assert_eq!(e.effect, [3., 4.]);
            assert_eq!(e.change, [0., 0.]);
        }
    }

    /// The determinant of the three-variable matrix with all off-diagonal
    /// entries -1 is -4. For y=x² about 0, the slope is zero but the
    /// midpoint at +/- 1 is 1. This diagnostic must survive cancellation.
    #[test]
    fn impossible_matrix_missing_result_and_curvature() {
        assert!(factor(3, &[(0, 1, -1.), (0, 2, -1.), (1, 2, -1.)]).is_err());
        assert!(factor(2, &[(1, 0, 0.), (0, 1, 1.)]).is_err());
        assert!(factor(2, &[(1, 0, f64::NAN)]).is_err());
        let l = factor(1, &[]).unwrap();
        assert_eq!(propagate(&[0., 1., 1., 0.25, 0.25], &l).unwrap().curvature, [1.]);
        assert!(propagate(&[0., f64::NAN, 1., 0.25, 0.25], &l).is_none());
    }
}
