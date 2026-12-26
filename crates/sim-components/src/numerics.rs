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
    /// Evidence of temporal resolution only. Equal runs can all be biased.
    pub fn method(&self) -> &'static str {
        if self.undecided || !self.error.is_finite() {
            "unresolved"
        } else if self.error == 0. {
            "unchanged"
        } else if self.confirmed() {
            "richardson"
        } else {
            "spread"
        }
    }

    /// Relative to the result in its own unit. A zero needs zero absolute
    /// error. An identical infinite life means no damage in any run.
    pub fn within(&self, value: f64, relative: f64) -> bool {
        !self.undecided
            && relative.is_finite()
            && relative > 0.0
            && !value.is_nan()
            && self.error.is_finite()
            && self.error >= 0.0
            && (self.error == 0.0 || (value.is_finite() && self.error <= relative * value.abs()))
    }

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
    // Keep an identical infinite life above. Any missing sample or
    // transition to/from infinity makes the comparison indeterminate.
    if steps.iter().chain([&run, &thinned]).any(|v| !v.is_finite()) {
        return Numerical {
            error: f64::INFINITY,
            sampling: if run == thinned { 0.0 } else { (run - thinned).abs() },
            order: None,
            undecided: true,
        };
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
        figure_unit(self.id, linear)
    }
}

pub(crate) fn figure_unit(id: &str, linear: bool) -> &'static str {
    match id.rsplit('_').next() {
        Some("nm") => ["N m", "N"][usize::from(linear)],
        Some("s") if id.ends_with("rad_s") => ["rad/s", "m/s"][usize::from(linear)],
        Some("s") if id.ends_with("_m_s") => "m/s",
        Some("s") => "s",
        Some("n") => "N",
        Some("w") => "W",
        Some("v") => "V",
        Some("deg") => "°",
        Some("count" | "ratio") => "1",
        Some("a") => "A",
        Some("k") => "K",
        Some("j") => "J",
        Some("rad") => "rad",
        _ => "m",
    }
}

pub(crate) fn figures(load: &CycleLoad) -> Vec<(&'static str, Option<usize>, f64)> {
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
    out.push(("braking_peak_w", None, load.braking_power_peak));
    for (id, value) in [
        ("belt_min_n", load.belt_tension.map(|p| p.0)),
        ("belt_max_n", load.belt_tension.map(|p| p.1)),
        ("slack_s", load.belt_slack_time),
        ("tooth_jumps_count", load.belt_tooth_jumps),
        ("span_detuning_ratio", load.belt_span_detuning),
        ("shaft_peak_n", load.radial_load_peak),
        ("condition_ratio", load.condition_peak),
        ("guide_peak_n", load.guide_load.map(|p| p.0)),
        ("guide_equivalent_n", load.guide_load.map(|p| p.1)),
        ("guide_speed_m_s", load.guide_speed),
        ("clearance_m", load.clearance),
        ("self_clearance_m", load.own_clearance),
        ("space_margin_m", load.space_margin),
        ("press_margin_deg", load.press_margin),
        ("wave_m", load.liquid_wave),
        ("slip_m", load.grip.map(|p| p[0])),
        ("placement_m", load.grip.map(|p| p[1])),
    ] {
        if let Some(value) = value {
            out.push((id, None, value));
        }
    }
    for (k, m) in load.motors.iter().enumerate() {
        for (id, value) in [
            ("load_angle_rad", m.load_angle),
            ("gearbox_peak_nm", m.gearbox_torque.map(|p| p.0)),
            ("gearbox_cubic_nm", m.gearbox_torque.map(|p| p.1)),
            ("gearbox_life_nm", m.gearbox_life_torque),
            ("radial_equivalent_n", m.radial_load_equivalent),
            ("radial_peak_n", m.radial_load_peak),
            ("wrap_rad", m.belt_wrap),
        ] {
            if let Some(value) = value {
                out.push((id, Some(k), value));
            }
        }
        let of = [
            ("peak_torque_nm", m.peak_torque),
            ("rms_torque_nm", m.rms_torque),
            ("peak_speed_rad_s", m.peak_speed),
            ("rms_current_a", m.rms_current),
            ("winding_rise_k", m.winding_rise),
            ("energy_in_j", m.energy_in),
            ("energy_regenerated_j", m.energy_regenerated),
            ("cubic_torque_nm", m.cubic_mean_torque),
            ("utilisation_ratio", m.utilisation),
            ("demand_nm", m.hardest[0]),
            ("available_nm", m.hardest[1]),
            ("thermal_ratio", m.thermal_utilisation),
            ("peak_current_a", m.peak_current),
            ("thermal_current_a", m.thermal_current),
            ("iron_loss_w", m.iron_loss),
            ("housing_rise_k", m.housing_rise),
            ("overload_ratio", m.drive_overload),
            ("regenerated_peak_w", m.peak_regenerated_power),
            ("regeneration_event_j", m.largest_regeneration),
            ("resistor_j", m.resistor_energy),
            ("resistor_peak_w", m.peak_resistor_power),
            ("dc_link_peak_v", m.peak_dc_link_voltage),
            ("mains_j", m.mains_energy),
            ("line_module_j", m.line_module_energy),
            ("line_module_peak_w", m.peak_line_module_power),
            ("discharge_j", m.discharge_energy),
            ("mean_speed_rad_s", m.mean_speed),
            ("heat_speed_rad_s", m.heat_speed),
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
    /// Accuracy is independent of whether the machine passes its limits.
    pub fn within(&self, relative: f64) -> bool {
        !self.figures.is_empty()
            && self.figures.iter().all(|f| f.numerical.within(f.value, relative))
            && self.checks.iter().all(|(v, n)| n.within(v.value, relative))
    }

    /// The checks' errors into the rows of the same cycle (`Band::numerical`).
    pub fn mark(&self, bands: &mut [Band]) {
        for band in bands.iter_mut().filter(|b| b.nominal) {
            let v = &band.verdict;
            let mut rows = self.checks.iter().filter(|(c, _)| c.check == v.check && c.motor == v.motor);
            // None belongs to a run that did not request an error study.
            // A missing or ambiguous observation after a study was actually
            // requested gives no finite accuracy bound for this verdict.
            band.numerical = Some(match (rows.next(), rows.next()) {
                (Some((_, n)), None) => *n,
                _ => Numerical { error: f64::INFINITY, sampling: f64::INFINITY, order: None, undecided: true },
            });
        }
    }
}

/// Runs the cycle of `cfg` (or the path set in it) at each step and compares. Five runs, side by side on the processors;
/// the one at a quarter of the step takes about four times as long as the config's own fixed sub-steps would, so this is
/// done where it is asked for.
pub fn study(entry: &MachineEntry, cfg: &Config) -> Result<Study, ConfigError> {
    let cfg = &crate::catalog::resolve(entry, cfg)?;
    let n = base_steps(cfg)?;
    let loads = on_all_cores(5, |k| match k {
        0..3 => integrate(entry, cfg, Some(n << (2 - k)), 1),
        3 => integrate(entry, cfg, None, 2),
        _ => configured_cycle(entry, cfg),
    })
    .into_iter()
    .collect::<Result<Vec<_>, _>>()?;
    let [quarter, half, whole, thinned, own] = loads.as_slice() else { unreachable!() };
    assess(cfg, [own, whole, half, quarter, thinned])
}

fn base_steps(cfg: &Config) -> Result<i64, ConfigError> {
    let n = cfg.positive("sim.substeps")?;
    if n.fract() != 0. || n > (crate::sim::MAX_SUBSTEPS / 4) as f64 {
        return Err(ConfigError::Invalid("sim.substeps".into()));
    }
    Ok(n as i64)
}

/// Three fixed internal intervals with identical control clocks and
/// setpoints. A pointwise comparison does not estimate unsampled peaks.
pub struct Trace {
    runs: [Sim; 3],
    samples: [Vec<f64>; 3],
}

impl Trace {
    pub fn new(entry: &MachineEntry, cfg: &Config, command: Option<&crate::Command>) -> Result<Self, ConfigError> {
        let n = base_steps(cfg)?;
        let build = |factor: i64| -> Result<Sim, ConfigError> {
            let fixed = fixed_config(cfg, n * factor)?;
            let mut sim = Sim::new(entry, &fixed)?;
            if let Some(cmd) = command {
                sim.command(cmd.clone()).map_err(|e| ConfigError::Invalid(e.key.into()))?;
            }
            Ok(sim)
        };
        Ok(Self { runs: [build(1)?, build(2)?, build(4)?], samples: Default::default() })
    }

    pub fn command(&mut self, command: &crate::Command) -> Result<(), crate::CommandError> {
        for sim in &mut self.runs {
            sim.command(command.clone())?;
        }
        Ok(())
    }

    pub fn step(&mut self) {
        for sim in &mut self.runs {
            sim.step();
        }
    }

    /// The observed integration error at one output instant. A refused
    /// command or a failed domain makes the comparison indeterminate.
    pub fn sample(&mut self, nominal: &Sim, out: &[f64], errors: &mut Vec<Numerical>) {
        let mut valid = nominal.pick_refused.is_none();
        for (sim, row) in self.runs.iter().zip(&mut self.samples) {
            sim.sample(row);
            valid &= sim.pick_refused.is_none() && sim.time() == nominal.time() && row.len() == out.len();
        }
        errors.clear();
        errors.extend(out.iter().enumerate().map(|(i, &y)| {
            let steps = if valid && y.is_finite() { self.samples.each_ref().map(|r| r[i]) } else { [f64::NAN; 3] };
            compare(y, steps, y)
        }));
    }
}

fn fixed_config(cfg: &Config, n: i64) -> Result<Config, ConfigError> {
    let mut changed = cfg.clone();
    changed.set("sim.substeps", n.into())?;
    if cfg.get("sim.step_tolerance").is_ok() {
        changed.set("sim.step_tolerance", 0.0.into())?;
    }
    Ok(changed)
}

fn integrate(
    entry: &MachineEntry,
    cfg: &Config,
    fixed: Option<i64>,
    stride: u64,
) -> Result<Arc<CycleLoad>, ConfigError> {
    let fixed = fixed.map(|n| fixed_config(cfg, n)).transpose()?;
    let mut sim = Sim::new(entry, fixed.as_ref().unwrap_or(cfg))?;
    sim.tally_stride = stride;
    analyse_cycle_with(&mut sim, false).map(Arc::new).map_err(|e| ConfigError::Invalid(e.key.into()))
}

/// Automatic refinement at unchanged controller clocks. Retain two prior
/// meshes. Only the new level and its sampling check need new integrations.
/// The returned figures belong to the finest fixed step, never the original
/// adaptive run. Stop after five halvings or at the simulator's hard limit.
pub fn converge(entry: &MachineEntry, cfg: &Config, relative: f64) -> Result<(Study, i64), ConfigError> {
    if !relative.is_finite() || !(0.0 < relative && relative < 1.0) {
        return Err(ConfigError::Invalid("relative".into()));
    }
    let cfg = &crate::catalog::resolve(entry, cfg)?;
    let base = base_steps(cfg)?;
    let mut n = base * 4;
    let mut levels =
        on_all_cores(2, |i| integrate(entry, cfg, Some(base << i), 1)).into_iter().collect::<Result<Vec<_>, _>>()?;
    loop {
        let pair = on_all_cores(2, |i| integrate(entry, cfg, Some(n), 1 + i as u64))
            .into_iter()
            .collect::<Result<Vec<_>, _>>()?;
        let study = assess(cfg, [&pair[0], &levels[0], &levels[1], &pair[0], &pair[1]])?;
        if study.within(relative) || n >= 32 * base || n * 2 > crate::sim::MAX_SUBSTEPS {
            return Ok((study, n));
        }
        levels[0] = levels[1].clone();
        levels[1] = pair[0].clone();
        n *= 2;
    }
}

fn assess(cfg: &Config, order: [&Arc<CycleLoad>; 5]) -> Result<Study, ConfigError> {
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
    for v in judged[1..].iter().flatten() {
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
            let turns = (0..5).any(|r| of(r).is_some_and(|c| c.ok != v.ok));
            let uncertainty = room.error.max(n.error);
            n.undecided |= room.undecided
                || turns
                || !uncertainty.is_finite()
                || (uncertainty > 0.0 && (v.value - v.limit).abs() <= uncertainty);
            (v, n)
        })
        .collect();
    Ok(Study { figures, checks })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_missing_or_ambiguous_study_cannot_confirm_a_pass() {
        let verdict = Verdict { check: "settling", motor: None, value: 1., limit: 2., ok: true };
        let row = (verdict.clone(), Numerical { error: 0., sampling: 0., order: None, undecided: false });
        for checks in [Vec::new(), vec![row.clone(), row.clone()]] {
            let mut bands = [Band::of(verdict.clone())];
            Study { figures: vec![], checks }.mark(&mut bands);
            let error = bands[0].numerical.unwrap();
            assert!(error.undecided && error.error.is_infinite());
            assert!(!crate::marks::Counts::of(&bands, false, 0).clean());
        }
    }

    /// At 1 % a 2 N peak allows exactly 0.02 N. At zero there is no
    /// relative scale. A missing run cannot meet even a loose target.
    #[test]
    fn convergence_uses_the_units_of_each_result() {
        let mut n = Numerical { error: 0.02, sampling: 0., order: None, undecided: false };
        assert!(n.within(-2., 0.01));
        assert!(!n.within(1.99, 0.01) && !n.within(0., 0.01));
        n.error = 0.;
        assert!(n.within(0., 0.01) && !n.within(f64::NAN, 0.01));
        n.undecided = true;
        assert!(!n.within(2., 0.99));
    }

    /// A missing run has no error bound. In particular max/min skip NaN and
    /// must never turn such a gap into a finite (or zero) uncertainty.
    #[test]
    fn missing_refinement_or_sampling_never_confirms_a_figure() {
        for missing in 0..5 {
            let mut xs = [1.0; 5];
            xs[missing] = f64::NAN;
            let [run, a, b, c, thin] = xs;
            let n = compare(run, [a, b, c], thin);
            assert!(n.error.is_infinite() && n.undecided && !n.confirmed(), "{missing}: {n:?}");
        }
    }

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
