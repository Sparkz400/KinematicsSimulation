//! How far the numerics alone may have a cycle's figures wrong: the cycle again with the integration's step at the
//! config's sub-steps, half and a quarter of them, and once with the figures taken from every second step only.
//!
//! The step compared is the one the mechanics and the currents are integrated with (`sim.substeps`). The base step
//! `sim.dt_s` is the drive's own current-controller cycle: another one is another drive, not a finer calculation.

use crate::Sim;
use crate::analysis::{Band, CycleLoad, Verdict, analyse_cycle_with, configured_cycle, on_all_cores, verdicts};
use sim_core::config::{Config, ConfigError};
use sim_core::machine::MachineEntry;
use std::sync::Arc;

/// The numerical error of one figure, in its unit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Numerical {
    /// The whole of it: the integration's, and the sampling's (`sampling`), or `RESOLUTION` of the figure where that is
    /// more; 0 where every run gave the same. Infinite where a run lacks the figure.
    pub error: f64,
    /// What taking the figure from every second step changes it by.
    pub sampling: f64,
    /// The order the figure closed in with, log2 of the ratio of its two changes on halving the step; `None` where it
    /// did not close in evenly (contacts, stick-slip, a peak that jumps to another moment) or changed by less than an
    /// encoder's count is worth (`RESOLUTION`).
    pub order: Option<f64>,
    /// Of a check: its result may be the other one without the error.
    pub undecided: bool,
}

impl Numerical {
    /// Whether the figure closes in as the method does (Runge-Kutta, fourth order): only then is Richardson's estimate
    /// what an infinitely fine step would give.
    pub fn confirmed(&self) -> bool {
        self.order.is_some_and(|p| (3.0..=5.5).contains(&p))
    }
}

/// What five runs cannot decide, as a share of a figure. The drives' encoders count: another step moves the moment of a
/// count, and a peak torque that hangs on one jumps by its worth, or in five runs just does not. Between runs with 1 to
/// 33 times the sub-steps of four shipped machines the peaks differed by up to 7e-4 (motor 1 of the arm on strain wave
/// gears), and by no less at 32 against 33 times.
const RESOLUTION: f64 = 1e-3;

/// A figure `run` as configured, at the sub-steps of the config, half and a quarter of them (`steps`), and from every
/// second step (`thinned`).
fn compare(run: f64, steps: [f64; 3], thinned: f64) -> Numerical {
    if steps.iter().chain([&thinned]).all(|v| *v == run) {
        return Numerical { error: 0.0, sampling: 0.0, order: None, undecided: false };
    }
    let floor = RESOLUTION * run.abs();
    let (first, second) = (steps[0] - steps[1], steps[1] - steps[2]);
    // Changes within what a count is worth are scatter: their ratio is chance, and no order.
    let order = (first * second > 0.0 && first.abs() > floor).then(|| (first / second).log2());
    let mut out = Numerical { error: 0.0, sampling: (run - thinned).abs(), order, undecided: false };
    let steps_error = if out.confirmed() {
        // Richardson: the finest still lacks a fifteenth of its last change, 1 / (2^4 - 1).
        (run - (steps[2] - second / 15.0)).abs() + second.abs() / 15.0
    } else {
        // Nothing says where it goes: twice what the runs lie apart.
        let ends = steps.iter().fold([run; 2], |[low, high], v| [low.min(*v), high.max(*v)]);
        2.0 * (ends[1] - ends[0])
    };
    let error = (steps_error + out.sampling).max(floor);
    out.error = if error.is_nan() { f64::INFINITY } else { error };
    out
}

/// A figure of the cycle that no check has: its name as `sim-cli analyze` heads the column, the motor, its value.
#[derive(Debug, Clone, PartialEq)]
pub struct Figure {
    pub id: &'static str,
    pub motor: Option<usize>,
    pub value: f64,
    pub numerical: Numerical,
}

impl Figure {
    /// Its label's key, `figure-<name>`.
    pub fn key(&self) -> String {
        format!("figure-{}", self.id.replace('_', "-"))
    }

    /// The unit, from the name's end; N and m/s on a linear motor (`linear`).
    pub fn unit(&self, linear: bool) -> &'static str {
        match self.id.rsplit('_').next() {
            Some("nm") => ["N m", "N"][usize::from(linear)],
            Some("s") if self.id.ends_with("rad_s") => ["rad/s", "m/s"][usize::from(linear)],
            Some("s") => "s",
            Some("a") => "A",
            Some("k") => "K",
            Some("j") => "J",
            Some("rad") => "rad",
            _ => "m",
        }
    }
}

fn figures(load: &CycleLoad) -> Vec<(&'static str, Option<usize>, f64)> {
    let mut out = vec![("cycle_s", None, load.duration)];
    let place = [
        ("path_error_peak_m", load.path_error_peak),
        ("path_error_rms_m", load.path_error_rms),
        ("tracking_error_peak_m", load.tracking_error_peak),
        ("dwell_error_peak_m", load.dwell_error_peak),
    ];
    let turn = [
        ("path_angle_error_peak_rad", load.path_angle_error_peak),
        ("path_angle_error_rms_rad", load.path_angle_error_rms),
        ("tracking_angle_error_peak_rad", load.tracking_angle_error_peak),
        ("dwell_angle_error_peak_rad", load.dwell_angle_error_peak),
    ];
    for (errors, unmeasured) in [place, turn].into_iter().zip(load.unmeasured) {
        let measured = errors.into_iter().filter(|(id, _)| !unmeasured && !(load.undwelt && id.starts_with("dwell")));
        out.extend(measured.map(|(id, value)| (id, None, value)));
    }
    for (k, m) in load.motors.iter().enumerate() {
        let of = [
            ("peak_torque_nm", m.peak_torque),
            ("rms_torque_nm", m.rms_torque),
            ("peak_speed_rad_s", m.peak_speed),
            ("rms_current_a", m.rms_current),
            ("winding_rise_k", m.winding_rise),
            ("energy_in_j", m.energy_in),
            ("energy_regenerated_j", m.energy_regenerated),
        ];
        out.extend(of.map(|(id, value)| (id, Some(k), value)));
    }
    out
}

/// What the numerics may have wrong in every figure and check of a config's cycle.
#[derive(Debug, Clone, PartialEq)]
pub struct Study {
    pub figures: Vec<Figure>,
    pub checks: Vec<(Verdict, Numerical)>,
}

impl Study {
    /// The checks' errors into the rows of the same cycle (`Band::numerical`).
    pub fn mark(&self, bands: &mut [Band]) {
        for band in bands.iter_mut().filter(|b| b.nominal) {
            let v = &band.verdict;
            let of = self.checks.iter().find(|(c, _)| c.check == v.check && c.motor == v.motor);
            band.numerical = of.map(|(_, n)| *n);
        }
    }
}

/// Runs the cycle of `cfg` (or the path set in it) at each step and compares. Five runs, side by side on the processors;
/// the one at a quarter of the step takes about four times as long as the config's own fixed sub-steps would, so this is
/// done where it is asked for.
pub fn study(entry: &MachineEntry, cfg: &Config) -> Result<Study, ConfigError> {
    let cfg = &crate::catalog::resolve(entry, cfg)?;
    let substeps = cfg.positive("sim.substeps")? as i64;
    let run = |k: usize| -> Result<Arc<CycleLoad>, ConfigError> {
        let mut changed = cfg.clone();
        // The longest first; the configured one last.
        let stride = match k {
            0..3 => {
                changed.set("sim.substeps", (substeps << (2 - k)).into())?;
                if cfg.get("sim.step_tolerance").is_ok() {
                    changed.set("sim.step_tolerance", 0.0.into())?;
                }
                1
            }
            3 => 2,
            _ => return configured_cycle(entry, cfg),
        };
        let mut sim = Sim::new(entry, &changed)?;
        sim.tally_stride = stride;
        analyse_cycle_with(&mut sim, false).map(Arc::new).map_err(|e| ConfigError::Invalid(e.key.into()))
    };
    let loads = on_all_cores(5, run).into_iter().collect::<Result<Vec<_>, _>>()?;
    let [quarter, half, whole, thinned, own] = loads.as_slice() else { unreachable!() };
    let order = [own, whole, half, quarter, thinned];

    let all = order.map(|load| figures(load));
    let numerical = |of: &dyn Fn(usize) -> f64| compare(of(0), [of(1), of(2), of(3)], of(4));
    let figures = all[0]
        .iter()
        .map(|&(id, motor, value)| {
            let of = |r: usize| all[r].iter().find(|f| f.0 == id && f.1 == motor).map_or(f64::NAN, |f| f.2);
            Figure { id, motor, value, numerical: numerical(&of) }
        })
        .collect();
    let judged = order.iter().map(|load| verdicts(cfg, load)).collect::<Result<Vec<_>, _>>()?;
    let mut rows = judged[0].clone();
    // A check only a finer run brought up (a DC link that just fills) is one this run had wrong.
    for v in judged[1..4].iter().flatten() {
        if !rows.iter().any(|r| r.check == v.check && r.motor == v.motor) {
            rows.push(v.clone());
        }
    }
    let checks = rows
        .into_iter()
        .map(|v| {
            let of = |r: usize| judged[r].iter().find(|c| c.check == v.check && c.motor == v.motor);
            let mut n = numerical(&|r| of(r).map_or(f64::NAN, |c| c.value));
            // The limit may move with the run too (S1 at the mean speed): the room between the two decides.
            let room = numerical(&|r| of(r).map_or(f64::NAN, |c| c.value - c.limit));
            let turns = (0..4).any(|r| of(r).is_some_and(|c| c.ok != v.ok));
            n.undecided = turns || (v.value - v.limit).abs() < room.error.max(n.error);
            (v, n)
        })
        .collect();
    Ok(Study { figures, checks })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A figure of 2 with an error of 0.16 h^4 at the step h: 2.16, 2.01, 2.000625 at 1, 1/2, 1/4. The changes are 0.15
    /// and 0.009375, their ratio 16, the order 4, and Richardson's estimate 2.000625 - 0.009375 / 15 = 2. A run as
    /// configured that gave 2.1 is off by 0.1, and the finest's own rest is 0.000625.
    #[test]
    fn a_fourth_order_figure_has_its_limit_estimated() {
        let n = compare(2.1, [2.16, 2.01, 2.000625], 2.1);
        assert!((n.order.unwrap() - 4.0).abs() < 1e-9 && n.confirmed(), "{n:?}");
        assert!((n.error - 0.100625).abs() < 1e-12, "{n:?}");
        // Runs that agree better than an encoder's count lets them: the count's worth stands.
        assert!((compare(2.0, [2.0, 2.0, 2.0 + 1e-9], 2.0).error - 2e-3).abs() < 1e-12);
    }

    /// 1.04, 1.02, 1.01 close in at first order, to 1.00: not the method's order, so no limit is estimated, and twice what
    /// the runs lie apart stands: 0.06 (0.03 is what a run of 1.03 is off by). 1.0, 1.3, 0.9 do not close in at all: 0.8.
    #[test]
    fn a_figure_without_the_order_keeps_the_whole_difference() {
        let first = compare(1.03, [1.04, 1.02, 1.01], 1.03);
        assert!(!first.confirmed() && (first.error - 0.06).abs() < 1e-12, "{first:?}");
        let none = compare(1.0, [1.0, 1.3, 0.9], 1.0);
        assert!(none.order.is_none() && (none.error - 0.8).abs() < 1e-12, "{none:?}");
        // A part that never wears, in every run; and one that does in some.
        assert_eq!(compare(f64::INFINITY, [f64::INFINITY; 3], f64::INFINITY).error, 0.0);
        assert_eq!(compare(f64::INFINITY, [1e9, f64::INFINITY, 1e9], 1e9).error, f64::INFINITY);
    }
}
