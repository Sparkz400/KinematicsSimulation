//! A gearbox measured on a bench of its own, against the simulator's laws for it: the no-load torque as it warms up
//! (`mech::GearDrag` with the lubricant's viscosity, and the seals' level of `mech::ShaftFriction`), the temperature that
//! torque alone brings it to, and the transmission error over a turn (`mech::TransmissionError`). Each is fitted on one
//! recording and predicts the others (`sim-cli fit --dataset`).

use crate::mech::{GearDrag, KELVIN, TransmissionError};
use crate::motor_fit::{Estimate, least_squares};
use crate::trace::{TraceError, columns, residual_stats};
use std::f64::consts::TAU;

/// The `test` of a dataset's recording that is read here, not replayed.
pub const TESTS: [&str; 2] = ["gearbox-warm-up", "transmission-error"];

/// The temperature the no-load torque and the viscosity are referred to, and the speed: 20 degC and 3000 r/min, where
/// the makers quote the torque (`thermal_feedback.reference_c`, `gearbox.no_load_speed_rpm`).
pub const REFERENCE_C: f64 = 20.0;
pub const REFERENCE_SPEED: f64 = 3000.0 * TAU / 60.0;
/// The seals' level goes with the viscosity to this power (`thermal_feedback.seal_viscosity_exponent`, an estimate).
const SEAL_EXPONENT: f64 = 0.33;

/// One run without a load, a row per window: temperatures in degC; at the input the mean of the speed's amount (rad/s) and
/// the mean power (W), which heat it; and the friction torque (N m) at the speed (rad/s) the window held, both 0 where it
/// held none. Apart, since a gearbox that swings to and fro spends much of a window speeding up and slowing down.
#[derive(Debug, Clone, PartialEq)]
pub struct WarmUp {
    pub time: Vec<f64>,
    pub lubricant: Vec<f64>,
    pub housing: Vec<f64>,
    pub ambient: Vec<f64>,
    pub mean_speed: Vec<f64>,
    pub power: Vec<f64>,
    pub steady_speed: Vec<f64>,
    pub steady_torque: Vec<f64>,
}

const WARM_UP: [&str; 8] = [
    "time",
    "lubricant temperature",
    "housing temperature",
    "ambient temperature",
    "mean speed",
    "power",
    "steady speed",
    "steady torque",
];

fn read<const N: usize>(text: &str, names: [&str; N]) -> Result<[Vec<f64>; N], TraceError> {
    let table = columns(text, &names.map(String::from))?;
    let rows = table[0].len();
    let bad = |detail: String| TraceError { key: "error-trace-column", detail };
    for (name, column) in names.iter().zip(&table) {
        if column.len() != rows || column.iter().any(|v| !v.is_finite()) {
            return Err(bad((*name).into()));
        }
    }
    if rows < 100 {
        return Err(TraceError { key: "error-trace-short", detail: String::new() });
    }
    if table[0].windows(2).any(|w| !(w[1] > w[0])) {
        return Err(bad(names[0].into()));
    }
    Ok(table.try_into().expect("a column per name"))
}

pub fn parse_warm_up(text: &str) -> Result<WarmUp, TraceError> {
    let [time, lubricant, housing, ambient, mean_speed, power, steady_speed, steady_torque] = read(text, WARM_UP)?;
    Ok(WarmUp { time, lubricant, housing, ambient, mean_speed, power, steady_speed, steady_torque })
}

impl WarmUp {
    /// The rows with a friction torque, the first minute left out.
    fn steady(&self) -> impl Iterator<Item = usize> + '_ {
        (0..self.time.len()).filter(|&i| self.steady_speed[i] > 0.0 && self.time[i] - self.time[0] > 60.0)
    }
}

/// The no-load torque's law: T = C o^m + T0 (o w / w_ref)^(2/3), o = nu(T) / nu_ref = exp(B (1/T - 1/T_ref)).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NoLoad {
    /// T0, N m at 3000 r/min and 20 degC (`gearbox.no_load_torque_nm`).
    pub torque: Estimate,
    /// C, N m at 20 degC (`motor.friction_coulomb_nm`, the motor's own seal and bearings in it).
    pub coulomb: Estimate,
    /// B, K (`thermal_feedback.viscosity_slope_k`).
    pub slope: Estimate,
}

impl NoLoad {
    pub fn torque_at(&self, speed: f64, celsius: f64) -> f64 {
        let oil = (self.slope.value * (1.0 / (celsius + KELVIN) - 1.0 / (REFERENCE_C + KELVIN))).exp();
        let drag = GearDrag { torque: self.torque.value, speed: REFERENCE_SPEED };
        self.coulomb.value * oil.powf(SEAL_EXPONENT) + drag.torque(speed, oil)
    }

    /// Fitted on the steady rows of `run`: it has to hold two speeds, or C and T0 cannot be told apart.
    pub fn fit(run: &WarmUp) -> Option<Self> {
        let rows: Vec<usize> = run.steady().collect();
        let mean = rows.iter().map(|&i| run.steady_torque[i]).sum::<f64>() / rows.len().max(1) as f64;
        let of = |p: &[f64]| {
            let at = |value| Estimate { value, error: 0.0 };
            Self { torque: at(p[0]), coulomb: at(p[1]), slope: at(p[2]) }
        };
        let residuals = |p: &[f64]| {
            let law = of(p);
            rows.iter().map(|&i| law.torque_at(run.steady_speed[i], run.lubricant[i]) - run.steady_torque[i]).collect()
        };
        let start = [mean, 0.1 * mean, 4000.0];
        let fit = least_squares(&start, &[mean, mean, 4000.0], &residuals)?;
        let at = |k: usize| Estimate { value: fit.values[k], error: fit.errors[k] };
        Some(Self { torque: at(0), coulomb: at(1), slope: at(2) })
    }

    /// RMS and worst difference on the steady rows of `run`, and their mean torque, N m.
    pub fn against(&self, run: &WarmUp) -> [f64; 3] {
        let rows: Vec<usize> = run.steady().collect();
        let (rms, worst) = residual_stats(
            rows.iter().map(|&i| self.torque_at(run.steady_speed[i], run.lubricant[i]) - run.steady_torque[i]),
        );
        [rms, worst, rows.iter().map(|&i| run.steady_torque[i]).sum::<f64>() / rows.len() as f64]
    }
}

/// Lubricant and housing as two heat stores: C_L T_L' = P - K_LH (T_L - T_H), C_H T_H' = K_LH (T_L - T_H) -
/// K_HE (T_H - T_E), P the friction's power (Marton et al.'s model, as in arXiv 2610.23881).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TwoStores {
    /// C_L and C_H, J/K.
    pub lubricant: f64,
    pub housing: f64,
    /// K_LH and K_HE, W/K.
    pub inside: f64,
    pub outside: f64,
}

impl TwoStores {
    /// The temperatures of lubricant and housing at the rows of `run` from its first row on, the power `power` (W) at a
    /// row and the lubricant's temperature there; explicit steps from row to row.
    fn course(&self, run: &WarmUp, power: impl Fn(usize, f64) -> f64) -> Vec<[f64; 2]> {
        let mut at = [run.lubricant[0], run.housing[0]];
        let mut out = vec![at];
        for i in 1..run.time.len() {
            let h = run.time[i] - run.time[i - 1];
            let passed = self.inside * (at[0] - at[1]);
            let lost = self.outside * (at[1] - run.ambient[i - 1]);
            at = [
                at[0] + h * (power(i - 1, at[0]) - passed) / self.lubricant,
                at[1] + h * (passed - lost) / self.housing,
            ];
            out.push(at);
        }
        out
    }

    /// Fitted on `run` with the power it measured.
    pub fn fit(run: &WarmUp) -> Option<Self> {
        // From the heat a warm gearbox of the size holds: P over the rate at which it starts to warm.
        let last = run.time.len() - 1;
        let power = |i: usize| run.power[i];
        let mean = (0..=last).map(power).sum::<f64>() / run.time.len() as f64;
        let rise = run.lubricant.iter().fold(0.0_f64, |m, t| m.max(t - run.ambient[0])).max(1.0);
        let loss = mean / rise;
        let store = 0.2 * loss * (run.time[last] - run.time[0]);
        let of =
            |p: &[f64]| Self { lubricant: p[0].exp(), housing: p[1].exp(), inside: p[2].exp(), outside: p[3].exp() };
        let residuals = |p: &[f64]| {
            let course = of(p).course(run, |i, _| power(i));
            course
                .iter()
                .zip(run.lubricant.iter().zip(&run.housing))
                .flat_map(|(c, (l, h))| [c[0] - l, c[1] - h])
                .collect()
        };
        let start = [store, 0.5 * store, 3.0 * loss, loss].map(f64::ln);
        Some(of(&least_squares(&start, &[1.0; 4], &residuals)?.values))
    }

    /// RMS and worst difference of the lubricant's temperature, K, predicted from the speed and the ambient alone: the
    /// friction by `law` at the temperature the model itself is at.
    pub fn against(&self, law: &NoLoad, run: &WarmUp) -> (f64, f64) {
        let course = self.course(run, |i, celsius| {
            // The friction at the speed held, over the way turned.
            let held = run.steady_speed[i];
            if held > 0.0 { run.mean_speed[i] * law.torque_at(held, celsius) } else { 0.0 }
        });
        residual_stats(course.iter().zip(&run.lubricant).map(|(c, t)| c[0] - t))
    }
}

/// A transmission error over the output's angle, rad.
#[derive(Debug, Clone, PartialEq)]
pub struct ErrorCurve {
    pub angle: Vec<f64>,
    pub error: Vec<f64>,
}

pub fn parse_error_curve(text: &str) -> Result<ErrorCurve, TraceError> {
    let [angle, error] = read(text, ["output angle", "transmission error"])?;
    Ok(ErrorCurve { angle, error })
}

/// How many orders `ErrorCurve::fit` takes at most, and the share of the curve's RMS that one more has to take off.
const MOST_ORDERS: usize = 12;
const WORTH: f64 = 0.02;

impl ErrorCurve {
    /// The orders [n per output turn, A rad, p rad] that make up the curve: one after the other the order that takes most
    /// off what is left (all of them fitted anew by linear least squares, with a constant), until the next takes off
    /// less than `WORTH` of the curve's RMS. Over whole turns the orders tried are those that repeat over them (over one
    /// turn 1, 2, 3 ..: a fraction would not come round again at the next); over less than a turn they lie a quarter of a
    /// period over the measured range apart. The highest is a sixth of the rows' own rate.
    pub fn fit(&self) -> Option<Vec<[f64; 3]>> {
        let (first, last) = (self.angle[0], self.angle[self.angle.len() - 1]);
        let turns = (last - first) / TAU;
        let highest = self.angle.len() as f64 / 6.0 / turns;
        let whole_turns = turns.round();
        let step =
            if whole_turns >= 1.0 && (turns - whole_turns).abs() < 0.02 { 1.0 / whole_turns } else { 0.25 / turns };
        let grid: Vec<f64> = (1..).map(|k| k as f64 * step).take_while(|n| *n <= highest).collect();
        let mut orders: Vec<f64> = Vec::new();
        let (mut values, mut left) = self.solved(&orders)?;
        let whole = residual_stats(left.iter().copied()).0;
        let mut now = whole;
        while orders.len() < MOST_ORDERS && now > 0.0 {
            // What an order alone takes off the residual: the largest amplitude at it.
            let amplitude = |n: f64| {
                let (s, c) = self.angle.iter().zip(&left).fold((0.0, 0.0), |(s, c), (x, r)| {
                    let (sin, cos) = (n * x).sin_cos();
                    (s + r * sin, c + r * cos)
                });
                s * s + c * c
            };
            // Two closer than half a period over the range cannot be told apart.
            let apart = |n: f64| orders.iter().all(|o| (o - n).abs() >= step.max(0.49 / turns));
            let next = grid
                .iter()
                .copied()
                .filter(|n| apart(*n))
                .map(|n| (amplitude(n), n))
                .max_by(|a, b| a.0.total_cmp(&b.0))?
                .1;
            let mut tried = orders.clone();
            tried.push(next);
            let Some((v, l)) = self.solved(&tried) else { break };
            let rms = residual_stats(l.iter().copied()).0;
            if now - rms < WORTH * whole {
                break;
            }
            (orders, values, left, now) = (tried, v, l, rms);
        }
        let mut out: Vec<[f64; 3]> = orders
            .iter()
            .enumerate()
            .map(|(k, n)| {
                let (s, c) = (values[1 + 2 * k], values[2 + 2 * k]);
                [*n, s.hypot(c), c.atan2(s)]
            })
            .collect();
        out.sort_by(|a, b| a[0].total_cmp(&b[0]));
        Some(out)
    }

    /// A constant and a sine and a cosine per order by linear least squares, and what they leave of the curve.
    fn solved(&self, orders: &[f64]) -> Option<(Vec<f64>, Vec<f64>)> {
        let row = |x: f64| -> Vec<f64> {
            std::iter::once(1.0).chain(orders.iter().flat_map(|n| [(n * x).sin(), (n * x).cos()])).collect()
        };
        let n = 1 + 2 * orders.len();
        let (mut a, mut b) = (vec![vec![0.0; n]; n], vec![0.0; n]);
        for (x, e) in self.angle.iter().zip(&self.error) {
            let f = row(*x);
            for i in 0..n {
                b[i] += f[i] * e;
                (0..n).for_each(|j| a[i][j] += f[i] * f[j]);
            }
        }
        let v = crate::motor_fit::solve_scaled(&a, &b)?;
        let left = self.angle.iter().zip(&self.error);
        let left = left.map(|(x, e)| e - row(*x).iter().zip(&v).map(|(f, v)| f * v).sum::<f64>()).collect();
        Some((v, left))
    }

    /// Of the curve without its mean (the two directions stand apart by the gear's lost motion): its RMS, and the RMS and
    /// worst difference of `model` without its mean from it, rad.
    pub fn against(&self, model: &TransmissionError) -> [f64; 3] {
        let modelled: Vec<f64> = self.angle.iter().map(|s| model.at(*s).0).collect();
        let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len() as f64;
        let (me, mm) = (mean(&self.error), mean(&modelled));
        let (rms, worst) = residual_stats(self.error.iter().zip(&modelled).map(|(e, m)| (e - me) - (m - mm)));
        [residual_stats(self.error.iter().map(|e| e - me)).0, rms, worst]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A run made by hand: 300 rad/s and 80 rad/s in turns of 600 s, C = 1 N m, T0 = 5 N m, B = 4000 K, C_L = 30 kJ/K,
    /// C_H = 18 kJ/K, 40 and 12 W/K, ambient 20 degC, rows of 5 s for 4 h. At rest the housing would stand
    /// P / 12 above ambient and the lubricant P / 40 above it.
    fn made() -> (NoLoad, TwoStores, WarmUp) {
        let at = |value| Estimate { value, error: 0.0 };
        let law = NoLoad { torque: at(5.0), coulomb: at(1.0), slope: at(4000.0) };
        let heat = TwoStores { lubricant: 3e4, housing: 1.8e4, inside: 40.0, outside: 12.0 };
        let time: Vec<f64> = (0..2880).map(|i| 5.0 * i as f64).collect();
        let speed: Vec<f64> = time.iter().map(|t| if (t / 600.0) as i64 % 2 == 0 { 300.0 } else { 80.0 }).collect();
        let n = time.len();
        let mut run = WarmUp {
            time,
            lubricant: vec![20.0; n],
            housing: vec![20.0; n],
            ambient: vec![20.0; n],
            // A tenth of the time speeding up and slowing down.
            mean_speed: speed.iter().map(|w| 0.9 * w).collect(),
            power: vec![0.0; n],
            steady_speed: speed.clone(),
            steady_torque: vec![0.0; n],
        };
        let course = heat.course(&run, |i, c| 0.9 * speed[i] * law.torque_at(speed[i], c));
        for (i, [l, h]) in course.into_iter().enumerate() {
            (run.lubricant[i], run.housing[i]) = (l, h);
            run.steady_torque[i] = law.torque_at(speed[i], l);
            run.power[i] = 0.9 * speed[i] * run.steady_torque[i];
        }
        (law, heat, run)
    }

    /// By hand at 50 degC and 1500 r/min with B = 4000 K: o = exp(4000 (1 / 323.15 - 1 / 293.15)) = 0.281749 (as in
    /// `mech`), so 1 * o^0.33 + 5 (o / 2)^(2/3) = 0.658387 + 1.353793 = 2.012 N m.
    #[test]
    fn the_no_load_torque_is_the_seals_level_and_the_drag() {
        let (law, ..) = made();
        let t = law.torque_at(0.5 * REFERENCE_SPEED, 50.0);
        assert!((t - 2.01218).abs() < 2e-4, "{t}");
    }

    #[test]
    fn a_warm_up_gives_its_law_and_its_heat_stores_back() {
        let (law, heat, run) = made();
        let fit = NoLoad::fit(&run).unwrap();
        for (got, want) in [(fit.torque, 5.0), (fit.coulomb, 1.0), (fit.slope, 4000.0)] {
            assert!((got.value / want - 1.0).abs() < 1e-4, "{got:?} for {want}");
        }
        let stores = TwoStores::fit(&run).unwrap();
        for (got, want) in
            [(stores.lubricant, 3e4), (stores.housing, 1.8e4), (stores.inside, 40.0), (stores.outside, 12.0)]
        {
            assert!((got / want - 1.0).abs() < 1e-3, "{got} for {want}");
        }
        assert!(heat.against(&law, &run).0 < 1e-9 && stores.against(&fit, &run).0 < 0.01);
        // One speed alone cannot tell the seals' level from the drag well: with none to turn at all there is no fit.
        assert!(NoLoad::fit(&WarmUp { steady_speed: vec![0.0; run.time.len()], ..run }).is_none());
    }

    /// Over one turn the orders found are whole ones, so that the curve holds at the next turn too.
    #[test]
    fn a_curve_over_a_turn_gives_orders_that_come_round() {
        let truth = TransmissionError::of(&[[1.0, 3e-5, -1.5], [46.0, 1.5e-5, 0.4], [90.0, 6e-6, 0.0]]);
        let turn = |from: f64| {
            let angle: Vec<f64> = (0..3600).map(|i| from + TAU * i as f64 / 3600.0).collect();
            let error = angle.iter().map(|s| truth.at(*s).0).collect();
            ErrorCurve { angle, error }
        };
        let found = turn(-TAU).fit().unwrap();
        assert!(found.iter().all(|o| (o[0] - o[0].round()).abs() < 1e-3), "{found:?}");
        let [whole, rms, _] = turn(0.0).against(&TransmissionError::of(&found));
        assert!(rms < 0.03 * whole, "{rms} of {whole}: {found:?}");
    }

    /// Three orders over 0.85 of a turn, one of them the teeth's: found, and with the sizes put in.
    #[test]
    fn the_orders_of_a_curve_are_found() {
        let angle: Vec<f64> = (0..2500).map(|i| -2.6 + 5.34 * i as f64 / 2499.0).collect();
        let put = [[3.0, 2e-4, 0.4], [20.0, 5e-5, -1.0], [65.0, 2e-5, 2.0]];
        let truth = TransmissionError::of(&put);
        let error = angle.iter().map(|s| 1e-3 + truth.at(*s).0).collect();
        let curve = ErrorCurve { angle, error };
        let found = curve.fit().unwrap();
        let [whole, rms, _] = curve.against(&TransmissionError::of(&found));
        assert!(rms < 0.05 * whole, "{rms} of {whole}: {found:?}");
        for [n, a, _] in put {
            let near = found.iter().min_by(|p, q| (p[0] - n).abs().total_cmp(&(q[0] - n).abs())).unwrap();
            assert!((near[0] - n).abs() < 0.3 && (near[1] / a - 1.0).abs() < 0.15, "{near:?} for {n}, {a}");
        }
    }
}
