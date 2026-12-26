//! Fixed-step integration. The core never looks at the wall clock.
//!
//! Classical Runge-Kutta 4 with sub-steps. The plan's default was a semi-implicit scheme; the
//! convergence and energy checks of the standard suite decide, and RK4 with 4 sub-steps passes them
//! without the core having to know which states are positions and which are velocities.

use crate::Machine;

pub struct Rk4 {
    k: [Vec<f64>; 4],
    tmp: Vec<f64>,
    /// Per relaxing entry e^(-rate h / 2), F(h / 2) and F(h) (`step_relaxing`).
    gone: Vec<[f64; 3]>,
    cached_h: f64,
    cached_rates: Vec<f64>,
    /// Per entry the largest size it has had (`seen`), which a run taken up again goes on from.
    pub most: Vec<f64>,
}

/// An entry of the state that never was larger than this (m, rad, their rates, J) is rounding, not motion: `Rk4::error`
/// takes its share of this.
const NOTHING: f64 = 1e-9;

/// An entry of the state that relaxes: y' = -rate y + N(t, y), the rate (above 0) held over the step, whatever else acts on
/// it in N. A winding's current: rate R / L (`Rk4::step_relaxing`).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Relaxing {
    pub entry: usize,
    pub rate: f64,
}

impl Rk4 {
    pub fn new(n: usize) -> Self {
        Self {
            k: std::array::from_fn(|_| vec![0.0; n]),
            tmp: vec![0.0; n],
            gone: Vec::new(),
            cached_h: 0.,
            cached_rates: Vec::new(),
            most: vec![0.0; n],
        }
    }

    pub fn step(&mut self, f: impl FnMut(&[f64], &mut [f64]), y: &mut [f64], h: f64) {
        self.step_relaxing(f, y, h, &[]);
    }

    /// `step` with the entries `relaxing` integrated by the factor e^(rate t) (Lawson's method, the same four stages), about
    /// the value each would settle at under the rate k_1 it has at the step's start, y_1 + k_1 / rate. What is left of the
    /// rate, n_i = k_i - k_1 + rate (y_i - y_1), is only what changes within the step, n_1 = 0. So the relaxation towards a
    /// value that stands still is exact for any h, and the whole stays of fourth order, as exact as the classic scheme
    /// where rate h is small. `f` gives the whole y', the relaxation with it. With E = e^(-rate h / 2) and
    /// F(t) = (1 - e^(-rate t)) / rate the stages are y + F(h/2) k_1, y + F(h/2) k_1 + h/2 n_2, y + F(h) k_1 + h E n_3,
    /// and the step y + F(h) k_1 + h/6 (2 E (n_2 + n_3) + n_4).
    pub fn step_relaxing(
        &mut self,
        mut f: impl FnMut(&[f64], &mut [f64]),
        y: &mut [f64],
        h: f64,
        relaxing: &[Relaxing],
    ) {
        let Self { k: [k1, k2, k3, k4], tmp, gone, cached_h, cached_rates, .. } = self;
        // The factors only depend on interval and ordered rates, even if a drive changed slots.
        if *cached_h != h || !cached_rates.iter().copied().eq(relaxing.iter().map(|r| r.rate)) {
            *cached_h = h;
            cached_rates.clear();
            cached_rates.extend(relaxing.iter().map(|r| r.rate));
            gone.clear();
            gone.extend(relaxing.iter().map(|r| {
                let half = (-0.5 * h * r.rate).exp_m1();
                [1.0 + half, -half / r.rate, -half * (2.0 + half) / r.rate]
            }));
        }
        // n in place of the whole rate.
        let changed = |k: &mut [f64], k1: &[f64], at: &[f64], y: &[f64]| {
            relaxing.iter().for_each(|r| k[r.entry] += r.rate * (at[r.entry] - y[r.entry]) - k1[r.entry]);
        };
        f(y, k1);
        for i in 0..y.len() {
            tmp[i] = y[i] + 0.5 * h * k1[i];
        }
        for (r, [_, half, _]) in relaxing.iter().zip(&*gone) {
            tmp[r.entry] = y[r.entry] + half * k1[r.entry];
        }
        f(tmp, k2);
        changed(k2, k1, tmp, y);
        for i in 0..y.len() {
            tmp[i] = y[i] + 0.5 * h * k2[i];
        }
        for (r, [_, half, _]) in relaxing.iter().zip(&*gone) {
            tmp[r.entry] += half * k1[r.entry];
        }
        f(tmp, k3);
        changed(k3, k1, tmp, y);
        for i in 0..y.len() {
            tmp[i] = y[i] + h * k3[i];
        }
        for (r, [left, _, whole]) in relaxing.iter().zip(&*gone) {
            tmp[r.entry] = y[r.entry] + whole * k1[r.entry] + h * left * k3[r.entry];
        }
        f(tmp, k4);
        changed(k4, k1, tmp, y);
        for (r, [left, _, whole]) in relaxing.iter().zip(&*gone) {
            // As the sum below has to have them.
            let i = r.entry;
            (k1[i], k2[i], k3[i]) = (6.0 / h * whole * k1[i], left * k2[i], left * k3[i]);
        }
        for i in 0..y.len() {
            y[i] += h / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
        }
    }

    /// How far the last step (of `h`, ended at `y`, its `relaxing` entries) is from the midpoint rule's, which its second
    /// stage gives for nothing: h / 6 (k_1 - 4 k_2 + 2 k_3 + k_4), an error of the third power of h where the step's own is of
    /// the fifth. The largest over the entries, each as a share of the largest size that entry has had; not a number where
    /// the step is none. Under a stiff rate r it grows with (r h)^3: it finds a step the fastest rate does not allow
    /// before it diverges.
    pub fn error(&mut self, y: &[f64], h: f64, relaxing: &[Relaxing]) -> f64 {
        let Self { k: [k1, k2, k3, k4], most, .. } = self;
        // (`step_relaxing` left in their k_1 what both rules take alike.)
        relaxing.iter().for_each(|r| k1[r.entry] = 0.0);
        let mut worst = 0.0f64;
        for i in 0..y.len() {
            let off = (h / 6.0 * (k1[i] - 4.0 * k2[i] + 2.0 * k3[i] + k4[i])).abs();
            let share = off / most[i].max(y[i].abs()).max(NOTHING);
            if !share.is_finite() {
                return f64::INFINITY;
            }
            worst = worst.max(share);
        }
        worst
    }

    /// Takes `y` for the entries' sizes (`error`): a step that is kept.
    pub fn seen(&mut self, y: &[f64]) {
        self.most.iter_mut().zip(y).for_each(|(most, y)| *most = most.max(y.abs()));
    }
}

/// Advances a machine by one base step `dt` with the torques held constant, as a drive would.
pub fn advance(machine: &dyn Machine, rk: &mut Rk4, state: &mut [f64], torque: &[f64], dt: f64, substeps: u32) {
    let h = dt / substeps as f64;
    for _ in 0..substeps {
        rk.step(|y, dy| machine.derivatives(y, torque, dy), state, h);
    }
}

/// The most parts a base step's sub-steps are cut into for the machine (`Machine::substeps_wanted`): a bound on what a
/// step can cost.
pub const MOST_CUTS: u32 = 256;

/// The longest run a front end takes, in base steps: 1e8 (some 10^4 s simulated at the usual 0.1 ms, minutes to hours of
/// computing). Beyond, it would seem to hang.
pub const MOST_RUN_STEPS: f64 = 1e8;

/// `advance` with each sub-step cut as the machine asks from the step's start (`Machine::substeps_wanted`, at most
/// `MOST_CUTS`); the cuts it took.
pub fn advance_refined(
    machine: &dyn Machine,
    rk: &mut Rk4,
    state: &mut [f64],
    torque: &[f64],
    dt: f64,
    substeps: u32,
) -> u32 {
    let cuts = machine.substeps_wanted(state, torque, dt, substeps).clamp(1, MOST_CUTS);
    advance(machine, rk, state, torque, dt, substeps * cuts);
    cuts
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn relaxation_reuses_only_identical_intervals_and_rates() {
        let mut rk = Rk4::new(1);
        let mut y = [1.0];
        let mut exponent = 0.;
        // y' = -a y, y(0)=1, hence y = exp(-sum a_i h_i).
        // Allow 16 eps for repeated additions and library exp rounding.
        for (rate, h) in [(2., 0.1), (2., 0.1), (3., 0.1), (3., 0.2)] {
            rk.step_relaxing(|s, k| k[0] = -rate * s[0], &mut y, h, &[Relaxing { entry: 0, rate }]);
            exponent -= rate * h;
            assert!((y[0] - exponent.exp()).abs() < 16. * f64::EPSILON);
        }
    }

    #[test]
    fn harmonic_oscillator_matches_closed_form() {
        let mut rk = Rk4::new(2);
        let mut y = [1.0, 0.0];
        for _ in 0..1000 {
            rk.step(
                |y, dy| {
                    dy[0] = y[1];
                    dy[1] = -y[0];
                },
                &mut y,
                1e-3,
            );
        }
        assert!((y[0] - 1f64.cos()).abs() < 1e-12);
        assert!((y[1] + 1f64.sin()).abs() < 1e-12);
    }

    #[test]
    fn error_falls_with_fourth_order() {
        let err = |n: usize| {
            let mut rk = Rk4::new(1);
            let mut y = [1.0];
            for _ in 0..n {
                rk.step(|y, dy| dy[0] = -y[0], &mut y, 1.0 / n as f64);
            }
            (y[0] - (-1f64).exp()).abs()
        };
        let ratio = err(10) / err(20);
        assert!(ratio > 14.0 && ratio < 18.0, "ratio {ratio}");
    }

    /// y' = -y from 1 over h: k_1 = -1, k_2 = -(1 - h/2), k_3 = -(1 - h/2 + h^2/4), k_4 = -(1 - h + h^2/2 - h^3/4), so that
    /// h/6 (k_1 - 4 k_2 + 2 k_3 + k_4) = h/6 (-h^2 + h^3/4) = -h^3/6 + h^4/24, the terms the midpoint rule lacks. As a
    /// share of 1, the largest it has been: at h = 0.1 1.625e-4, at 0.05 2.0573e-5. A rate of 1e5 1/s in a step of
    /// 62.5 us, r h = 6.25, which RK4 blows up (its bound is 2.785), reads 6.25^3/6 - 6.25^4/24 = -22.9 of the 1 it
    /// started at, over the 37.2 it blew up to: 0.62, which no tolerance takes.
    #[test]
    fn the_error_of_a_step_is_what_the_midpoint_rule_lacks() {
        let error = |rate: f64, h: f64| {
            let (mut rk, mut y) = (Rk4::new(1), [1.0]);
            rk.seen(&y);
            rk.step(|y, dy| dy[0] = -rate * y[0], &mut y, h);
            rk.error(&y, h, &[])
        };
        assert!((error(1.0, 0.1) - 1.625e-4).abs() < 1e-12);
        assert!((error(1.0, 0.05) - (0.05f64.powi(3) / 6.0 - 0.05f64.powi(4) / 24.0)).abs() < 1e-12);
        assert!(error(1e5, 62.5e-6) > 0.5);
        assert_eq!(error(1e200, 1.0), f64::INFINITY);
    }

    /// A winding at a constant voltage and speed, i' = (u - e - R i) / L, u = 324 V against a back-EMF e = 300 V, R = 2 ohm,
    /// L = 4 mH from 1 A: i(t) = 12 - 11
    /// e^(-500 t), over one step of 6 ms (h R / L = 3) 12 - 11 e^-3 = 11.452342 A. The relaxing step is that; the classic
    /// one, 12 - 11 (1 - 3 + 9/2 - 27/6 + 81/24) = -3.125 A, is not.
    #[test]
    fn a_winding_at_a_constant_voltage_and_speed_is_exact_at_any_step() {
        let run = |relaxing: &[Relaxing]| {
            let mut y = [1.0];
            Rk4::new(1).step_relaxing(|y, dy| dy[0] = (324.0 - 300.0 - 2.0 * y[0]) / 4e-3, &mut y, 6e-3, relaxing);
            y[0]
        };
        let exact = 12.0 - 11.0 * (-3f64).exp();
        assert!((exact - 11.452342).abs() < 1e-6);
        assert!((run(&[Relaxing { entry: 0, rate: 500.0 }]) - exact).abs() < 1e-12);
        assert!((run(&[]) + 3.125).abs() < 1e-9);
    }

    /// Why the winding is not split off: a motor, L i' = u - R i - k w, J w' = k i - c w^3 (R 2 ohm, L 4 mH, k 0.5, J 2e-4
    /// kg m^2, c 1e-5, u 24 V), and its energy, the integral of u i - R i^2 - c w^4 less what L i^2 / 2 + J w^2 / 2 gained, 0,
    /// over 5 ms. Halving the step cuts the relaxing step's errors at least 2^4 = 16 times (the energy's 22), those of a Strang splitting (the winding
    /// exactly over half a step at the speed held, the rotor by RK4 over a step at the current held, the winding again)
    /// 2^2 = 4 times; at 0.25 ms (h R / L = 0.125) the splitting is off by over a hundred times as much, in the current and
    /// in the energy.
    #[test]
    fn the_relaxing_step_keeps_the_order_and_the_energy_a_splitting_loses() {
        let (r, l, k, j, c, u, t) = (2.0, 4e-3, 0.5, 2e-4, 1e-5, 24.0, 5e-3);
        let start = [1.0, 0.0, 0.0];
        // Current, speed and the energy taken in.
        let relaxing = |n: usize| {
            let (mut rk, mut y) = (Rk4::new(3), start);
            let rates = |y: &[f64], dy: &mut [f64]| {
                dy[0] = (u - r * y[0] - k * y[1]) / l;
                dy[1] = (k * y[0] - c * y[1].powi(3)) / j;
                dy[2] = (u - r * y[0]) * y[0] - c * y[1].powi(4);
            };
            for _ in 0..n {
                rk.step_relaxing(rates, &mut y, t / n as f64, &[Relaxing { entry: 0, rate: r / l }]);
            }
            y
        };
        let split = |n: usize| {
            let (mut rk, mut y, h) = (Rk4::new(2), start, t / n as f64);
            // i = e + d e^(-s R / L) towards e = (u - k w) / R; the integrals of i and i^2 with it.
            let winding = |y: &mut [f64; 3], s: f64| {
                let e = (u - k * y[1]) / r;
                let (d, gone) = (y[0] - e, (-s * r / l).exp());
                let sum = e * s + d * (1.0 - gone) * l / r;
                let squares =
                    e * e * s + 2.0 * e * d * (1.0 - gone) * l / r + 0.5 * d * d * (1.0 - gone * gone) * l / r;
                y[2] += u * sum - r * squares;
                y[0] = e + d * gone;
            };
            for _ in 0..n {
                winding(&mut y, 0.5 * h);
                let i = y[0];
                let rotor = |w: &[f64], dw: &mut [f64]| {
                    (dw[0], dw[1]) = ((k * i - c * w[0].powi(3)) / j, -c * w[0].powi(4));
                };
                rk.step(rotor, &mut y[1..], h);
                winding(&mut y, 0.5 * h);
            }
            y
        };
        let exact = relaxing(20_000)[0];
        let stored = |y: &[f64; 3]| 0.5 * (l * y[0] * y[0] + j * y[1] * y[1]);
        let off = |y: [f64; 3]| [(y[0] - exact).abs(), (y[2] - stored(&y) + stored(&start)).abs()];
        let (whole, whole_fine) = (off(relaxing(20)), off(relaxing(40)));
        let (parts, parts_fine) = (off(split(20)), off(split(40)));
        for (k, what) in ["current", "energy"].iter().enumerate() {
            let (a, b) = (whole[k] / whole_fine[k], parts[k] / parts_fine[k]);
            assert!(a > 14.0, "{what}: relaxing {a}");
            assert!((3.9..4.1).contains(&b), "{what}: split {b}");
            assert!(parts[k] > 1e2 * whole[k], "{what}: {} against {}", parts[k], whole[k]);
        }
    }
}
