//! The verdicts over the bounds of the uncertain values: their bands, their worst case, and which value counts most.

use super::*;
use crate::sim::Sim;
use sim_core::{Config, ConfigError, MachineEntry};
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

/// Individual endpoints, followed by every joint endpoint of two to six
/// named parameters. A finite design of experiments, not an enclosure of
/// the interior. Empty selection requests individual endpoints only.
pub fn endpoint_cases(
    bounds: &[(String, f64, f64)],
    crossed: &[String],
) -> Result<Vec<Vec<(String, f64)>>, ConfigError> {
    let bad = || ConfigError::Invalid("bounds".into());
    if !crossed.is_empty() && !(2..=6).contains(&crossed.len()) {
        return Err(bad());
    }
    let mut cases = Vec::new();
    for (name, lo, hi) in bounds {
        if !lo.is_finite() || !hi.is_finite() || lo > hi {
            return Err(bad());
        }
        cases.push(vec![(name.clone(), *lo)]);
        if lo != hi {
            cases.push(vec![(name.clone(), *hi)]);
        }
    }
    let mut axes = Vec::new();
    for key in crossed {
        let b = bounds.iter().find(|b| b.0 == *key).ok_or_else(|| ConfigError::Invalid(key.clone()))?;
        if axes.contains(&b) || b.1 == b.2 {
            return Err(ConfigError::Invalid(key.clone()));
        }
        axes.push(b);
    }
    if !axes.is_empty() {
        for mask in 0..(1usize << axes.len()) {
            cases.push(
                axes.iter()
                    .enumerate()
                    .map(|(i, b)| (b.0.clone(), if mask & (1 << i) == 0 { b.1 } else { b.2 }))
                    .collect(),
            );
        }
    }
    Ok(cases)
}

#[test]
fn endpoint_design_keeps_every_sign_combination() {
    // Three pairs individually, then 2^3 simultaneous combinations.
    let b = ["x", "y", "z"].map(|k| (k.to_owned(), -1., 1.));
    let names = ["x", "y", "z"].map(String::from);
    let cases = endpoint_cases(&b, &names).unwrap();
    assert_eq!(cases.len(), 14);
    let codes = cases[6..]
        .iter()
        .map(|c| c.iter().enumerate().fold(0usize, |s, (i, p)| s + (usize::from(p.1 > 0.) << i)))
        .collect::<Vec<_>>();
    assert_eq!(codes, (0..8).collect::<Vec<_>>());
    assert!(endpoint_cases(&b, &["x".into(), "x".into()]).is_err());
    assert!(endpoint_cases(&b, &["x".into(), "missing".into()]).is_err());
}

/// The low and high bound of every uncertain parameter of a config, as (path, low, high).
///
/// The table `[bounds]` mirrors the config: where the config has `[friction_x] coulomb_n = 15.0`, it has
/// `friction_x.coulomb_n = [10.0, 20.0]`, in the unit of the value. A pair and not a relative width,
/// because the parameter panel and the translation check skip arrays (`Config::leaves`), so bounds need
/// no labels, and because a value of zero can have bounds this way. A bound on a value the config does
/// not have, or one that is not a low and a high number, is refused. A bound on a value that only an effect that
/// is off uses (`PATH_EFFECTS`, e.g. `thermal.*` without effects.part_heating), or that no cycle uses (the DC link's
/// discharge while disabled), is checked and left out.
/// A part by name (`[parts]`, `--motor`, `--drive`, ...) re-centres the bounds of the values it puts in: they are/// scaled by the part's value over the config's own (`catalog::set`), so that a band written for the config's motor and/// drive keeps its relative width around the named part's value. A list taken from a config before its parts were/// applied is read anew from the resolved config by the functions that run the bounds (`followed`).
pub fn bounds(cfg: &Config) -> Result<Vec<(String, f64, f64)>, ConfigError> {
    bounds_and(cfg, |_| false)
}

/// `bounds`, with those that no cycle uses but `also` does (a stop its brakes).
pub(crate) fn bounds_and(cfg: &Config, also: impl Fn(&str) -> bool) -> Result<Vec<(String, f64, f64)>, ConfigError> {
    fn walk(
        path: &str,
        value: &toml::Value,
        cfg: &Config,
        out: &mut Vec<(String, f64, f64)>,
    ) -> Result<(), ConfigError> {
        if let Some(table) = value.as_table() {
            return table.iter().try_for_each(|(key, v)| {
                walk(&if path.is_empty() { key.clone() } else { format!("{path}.{key}") }, v, cfg, out)
            });
        }
        cfg.f64(path)?;
        // A value that is an integer is a count (teeth, substeps): its bounds are whole numbers too. A config from
        // `load_config` has a float key as a float however it was written (`Config::floats_as_in`).
        let whole = |v: f64| !cfg.get(path).is_ok_and(toml::Value::is_integer) || v.fract() == 0.0;
        match cfg.f64s(&format!("bounds.{path}"))?[..] {
            [low, high] if low <= high && whole(low) && whole(high) => out.push((path.into(), low, high)),
            _ => return Err(ConfigError::Invalid(format!("bounds.{path}"))),
        }
        Ok(())
    }
    let mut out = Vec::new();
    if let Ok(table) = cfg.get("bounds") {
        walk("", table, cfg, &mut out)?;
    }
    out.retain(|(path, ..)| also(path) || !effect_off(cfg, path));
    Ok(out)
}

/// `bounds` as the config resolved from `cfg` has them, where they are `cfg`'s own `[bounds]`: a part by name has
/// re-centred those of the values it set (see `bounds`). A bound given otherwise (the caller's own range), or one the
/// resolved config has none for, is kept.
pub(crate) fn followed(cfg: &Config, resolved: &Config, bounds: &[(String, f64, f64)]) -> Vec<(String, f64, f64)> {
    let own = |c: &Config, path: &str| match c.f64s(&format!("bounds.{path}")).as_deref() {
        Ok([low, high]) => Some((*low, *high)),
        _ => None,
    };
    bounds
        .iter()
        .map(|(path, low, high)| {
            let (low, high) = match (own(cfg, path), own(resolved, path)) {
                (Some(given), Some(now)) if given == (*low, *high) => now,
                _ => (*low, *high),
            };
            (path.clone(), low, high)
        })
        .collect()
}

/// Sets a bounded value in the type its key has. `set_text("{path} = {value:?}")` wrote a float, which an integer key
/// refused with a Type error that ended the whole band run. An integer key takes the value rounded (`bounds` keeps its
/// bounds whole; a sampled value between them is rounded to a count).
pub fn set_bounded(cfg: &mut Config, path: &str, value: f64) -> Result<(), ConfigError> {
    let value = if cfg.get(path)?.is_integer() {
        toml::Value::Integer(value.round() as i64)
    } else {
        toml::Value::Float(value)
    };
    cfg.set(path, value)?;
    // A motor's torque constant only falls as its iron saturates: the one at the highest current is at most the one at
    // rest, whichever of the two the bound moves.
    let table =
        ["torque_constant_at_max_current_nm_a", "torque_constant_nm_a"].iter().find_map(|k| path.strip_suffix(k));
    if let Some(table) = table {
        let highest = format!("{table}torque_constant_at_max_current_nm_a");
        let constant = cfg.f64(&format!("{table}torque_constant_nm_a"));
        if let (Ok(constant), Ok(at_most)) = (constant, cfg.f64(&highest))
            && at_most > constant
        {
            cfg.set(&highest, constant.into())?;
        }
    }
    Ok(())
}

/// Values (by the start of their path) that only some effects use, and those effects: they change nothing while all
/// of them are off. None: a value no cycle uses, the discharge of a disabled drive's DC link. The parts warm with
/// effects.thermal_feedback too (`sim::heats`).
const PATH_EFFECTS: [(&str, &[&str]); 51] = [
    ("gripper.jaw_", &["gripper_dynamics"]),
    ("gripper.finger_", &["gripper_dynamics"]),
    ("gripper.valve_", &["gripper_dynamics"]),
    ("gripper.part_", &["gripper_dynamics"]),
    ("gripper.stiffness_", &["gripper_dynamics"]),
    ("gripper.compliance_damping_ratio", &["gripper_dynamics"]),
    ("drive.standstill_", &["standstill_current_reduction"]),
    ("follower.roller_width_m", &["follower_lift_off"]),
    ("follower.contact_", &["follower_lift_off"]),
    ("follower.guide_friction_n", &["follower_lift_off"]),
    ("thermal.", &["part_heating", "thermal_feedback"]),
    ("motor.pole_pairs", &["field_weakening"]),
    ("motor.d_inductance_h", &["field_weakening"]),
    ("motor.winding_resistance_share", &["motor_thermal_nodes"]),
    ("motor.winding_time_constant_s", &["motor_thermal_nodes"]),
    ("ratings.drive_base_load_current_a", &["drive_overload"]),
    ("ratings.drive_overload_time_constant_s", &["drive_overload"]),
    ("ratings.drive_max_current_time_s", &["drive_overload"]),
    ("ratings.drive_chip_", &["drive_overload"]),
    ("motor.magnet_temperature_coefficient_1_k", &["magnet_temperature"]),
    ("ratings.braking_resistor_time_constant_s", &["braking_resistor_heating"]),
    ("ratings.braking_resistor_rated_rise_k", &["braking_resistor_heating"]),
    ("thermal_feedback.", &["thermal_feedback"]),
    ("idler.", &["idlers"]),
    ("cable_chain.", &["cable_chain"]),
    ("process.", &["process_force"]),
    ("belt.tooth_mesh_stiffness_n_m", &["belt_tooth_stiffness"]),
    ("belt.damping_time_s", &["belt_material_damping"]),
    ("belt.tooth_jump_factor", &["belt_tooth_jump"]),
    ("ratings.line_module_efficiency", &["dc_link"]),
    ("ratings.dc_link_discharge_", &[]),
    // The brakes' delays act only while the drives stop or start, which a cycle never does.
    ("brake.", &[]),
    ("motor.friction_breakaway_nm", &["motor_stiction"]),
    ("motor.friction_stribeck_rad_s", &["motor_stiction"]),
    ("slide.friction_breakaway_n", &["slide_presliding"]),
    ("slide.friction_stribeck_m_s", &["slide_presliding"]),
    ("slide.presliding_stiffness_n_m", &["slide_presliding"]),
    ("slide.friction_film_speed_m_s", &["film_friction"]),
    ("screw.friction_coefficient", &["screw_lead_efficiency"]),
    ("screw.fixed_bearing_at_m", &["screw_stiffness_with_position"]),
    ("gearbox.no_load_", &["gearbox_drag"]),
    ("gearbox.lost_motion_band_rad", &["gearbox_lost_motion"]),
    ("gearbox.hysteresis_rad", &["gearbox_lost_motion"]),
    ("gearbox.transmission_error_", &["transmission_error"]),
    // The knees and the upper stiffnesses; not stiffness_nm_rad, which every model uses.
    ("gearbox.stiffness_t", &["gearbox_stiffness_curve"]),
    ("gearbox.stiffness_k", &["gearbox_stiffness_curve"]),
    ("base.", &["base_compliance"]),
    ("link_bending.", &["link_bending"]),
    ("beam.", &["beam_sag"]),
    ("tool_flex.z_axis_bending_stiffness_nm2", &["z_axis_bending"]),
    ("mass.elbow_twist_inertia_kgm2", &["arm_tube_inertia"]),
];

/// Whether `path` is a value only an effect uses (`PATH_EFFECTS`), and that effect is off in `cfg`, or a value no cycle
/// uses (the warmth of a gearbox where there is none): varying it would only run the cycle again for nothing.
fn effect_off(cfg: &Config, path: &str) -> bool {
    // A coupling (a ratio of 1 on every motor) warms no gearbox.
    if path.starts_with("thermal.gearbox_")
        && cfg.leaves().iter().all(|(key, ratio)| {
            !(key.starts_with("gearbox.") && key.ends_with(".ratio")) || ratio.as_float() == Some(1.0)
        })
    {
        return true;
    }
    PATH_EFFECTS.iter().any(|(start, effects)| {
        path.starts_with(start) && !effects.iter().any(|effect| cfg.bool(&format!("effects.{effect}")).unwrap_or(false))
    })
}

/// A verdict with what the uncertain parameters do to it: the lowest and the highest value it took, and
/// whether it passed every time. `verdict` is the one of the config as it is; for a check that only a
/// bound brings up (the braking resistor, once the DC link is full) it is the first one seen, and `nominal` is false:
/// a front end shows no value, limit or result of the config as it is for it.
#[derive(Debug, Clone, PartialEq)]
pub struct Band {
    pub verdict: Verdict,
    pub low: f64,
    pub high: f64,
    /// The config as it is has this row (run 0).
    pub nominal: bool,
    /// The lowest and the highest limit over the runs: a limit with `[bounds]` of its own (a guide's rating, the DC
    /// link's room) moves too, and a worst case can fail on the limit alone.
    pub limit_low: f64,
    pub limit_high: f64,
    /// The worst case passes. Only then does the verdict pass with margin.
    pub ok: bool,
    /// The share of the runs in which the check passed, the config as it is among them. A run in which the
    /// check did not come up has passed it.
    pub share: f64,
    /// What the numerics may have wrong in the verdict of the config as it is; `None`: not checked (`numerics::study`).
    pub numerical: Option<crate::numerics::Numerical>,
}

impl Band {
    /// The band of one run's verdict: no bounds, the config as it is.
    pub fn of(verdict: Verdict) -> Self {
        let (value, limit, ok) = (verdict.value, verdict.limit, verdict.ok);
        Band {
            low: value,
            high: value,
            nominal: true,
            limit_low: limit,
            limit_high: limit,
            ok,
            share: 1.0,
            numerical: None,
            verdict,
        }
    }

    /// `share` for showing with this many decimals: cut off, not rounded, so that a share below 1 never
    /// reads as 1 (one failed run in 2001 is 0.999, not 1.000).
    pub fn share_shown(&self, decimals: i32) -> f64 {
        // The 1e-9 keeps a share of whole digits whose product comes out a rounding below them on its digit.
        let scale = 10f64.powi(decimals);
        (self.share * scale + 1e-9).floor() / scale
    }
}

/// How many cycles `configured_cycle` keeps.
const KEPT_CYCLES: usize = 8;

/// The cycle of a config as it is configured (its parts in), measured without the effect views, as `analyse_cycle_with`
/// on a new `Sim` gives it. The last few are kept, by machine, config and the contents of the files it names: the
/// verdicts, the error bands, the worst case, the sensitivities, the report and what helps the cycle each start from
/// this run, and a run is the same whenever it is made (docs/validation.md). The changed configs of a search are not
/// kept: each is run once.
pub fn configured_cycle(entry: &MachineEntry, cfg: &Config) -> Result<Arc<CycleLoad>, ConfigError> {
    static KEPT: Mutex<VecDeque<(Vec<u8>, Arc<CycleLoad>)>> = Mutex::new(VecDeque::new());
    // A run that panicked did so outside the lock.
    let kept = || KEPT.lock().unwrap_or_else(|e| e.into_inner());
    check_cancelled();
    let mut key = format!("{}\n{}", entry.id, cfg.to_text()?).into_bytes();
    for (_, file) in cfg.named_files() {
        key.push(0);
        key.extend(sim_core::files::read(&file).unwrap_or_default());
    }
    if let Some((_, load)) = kept().iter().find(|(k, _)| *k == key) {
        return Ok(load.clone());
    }
    let load = cycle_of(entry, cfg)?;
    let load = Arc::new(load);
    let mut kept = kept();
    kept.truncate(KEPT_CYCLES - 1);
    kept.push_front((key, load.clone()));
    Ok(load)
}

/// The cycle of `cfg` in a run of its own.
fn cycle_of(entry: &MachineEntry, cfg: &Config) -> Result<CycleLoad, ConfigError> {
    let mut sim = Sim::new(entry, cfg)?;
    analyse_cycle_with(&mut sim, false).map_err(|e| sim.told(e))
}

/// The cycle of a config, judged; `configured`: the config as it is, not one a search changed (`configured_cycle`).
fn judged(entry: &MachineEntry, cfg: &Config, configured: bool) -> Result<Vec<Verdict>, ConfigError> {
    if configured {
        return verdicts(cfg, &*configured_cycle(entry, cfg)?);
    }
    let load = cycle_of(entry, cfg)?;
    verdicts(cfg, &load)
}

/// The cycle of each config `make(0..count)` makes, judged; the runs are independent, so they share the processors.
/// In the order of `make`. `configured`: run 0 is the config as it is.
fn judge_each(
    entry: &MachineEntry,
    configured: bool,
    count: usize,
    make: impl Fn(usize) -> Result<Config, ConfigError> + Sync,
) -> Vec<Result<Vec<Verdict>, ConfigError>> {
    on_all_cores(count, |run| make(run).and_then(|cfg| judged(entry, &cfg, configured && run == 0)))
}

/// The bands of the cycle of `cfg` (already with its parts in) and of the configs `changed(0..count)` makes of
/// it. The runs are independent, so they share the processors; the bands come out the same in any case.
fn envelope(
    entry: &MachineEntry,
    cfg: &Config,
    count: usize,
    changed: impl Fn(usize) -> Result<Config, ConfigError> + Sync,
) -> Result<Vec<Band>, ConfigError> {
    // Run 0 is the config as it is.
    bands_of(judge_each(entry, true, count + 1, |run| if run == 0 { Ok(cfg.clone()) } else { changed(run - 1) }))
}

/// The bands of these judged runs: per check the envelope, whether every run passed, and the share that did.
fn bands_of(runs: Vec<Result<Vec<Verdict>, ConfigError>>) -> Result<Vec<Band>, ConfigError> {
    // The failed runs are counted and divided once: subtracting 1 / total per failure left -5e-16 where all failed.
    let (total, mut bands, mut failed) = (runs.len(), Vec::<Band>::new(), Vec::<usize>::new());
    for (run, verdicts) in runs.into_iter().enumerate() {
        for v in verdicts? {
            let fails = usize::from(!v.ok);
            match bands.iter().position(|b| b.verdict.check == v.check && b.verdict.motor == v.motor) {
                Some(k) => {
                    let b = &mut bands[k];
                    (b.low, b.high, b.ok) = (b.low.min(v.value), b.high.max(v.value), b.ok && v.ok);
                    (b.limit_low, b.limit_high) = (b.limit_low.min(v.limit), b.limit_high.max(v.limit));
                    failed[k] += fails;
                }
                None => {
                    bands.push(Band {
                        low: v.value,
                        high: v.value,
                        nominal: run == 0,
                        limit_low: v.limit,
                        limit_high: v.limit,
                        ok: v.ok,
                        share: 1.0,
                        numerical: None,
                        verdict: v,
                    });
                    failed.push(fails);
                }
            }
        }
    }
    for (band, failed) in bands.iter_mut().zip(failed) {
        band.share = (total - failed) as f64 / total as f64;
    }
    Ok(bands)
}

/// The verdicts of the cycle with error bands: the cycle is run with the config as it is and with each
/// parameter of `bounds` (path, low, high; see `bounds`) at its low and at its high value, one at a
/// time, two runs per parameter. A band is the envelope of all these runs.
///
/// One at a time ignores interactions: two parameters that are both off can take a verdict beyond its
/// band. The band says which verdicts are safe against any single uncertain value, no more;
/// `verdict_bands_sampled` moves them all at once.
pub fn verdict_bands(
    entry: &MachineEntry,
    cfg: &Config,
    bounds: &[(String, f64, f64)],
) -> Result<Vec<Band>, ConfigError> {
    let resolved = &crate::catalog::resolve(entry, cfg)?;
    let (bounds, cfg) = (&followed(cfg, resolved, bounds), resolved);
    envelope(entry, cfg, 2 * bounds.len(), |run| {
        let ((path, low, high), mut changed) = (&bounds[run / 2], cfg.clone());
        set_bounded(&mut changed, path, if run % 2 == 0 { *low } else { *high })?;
        Ok(changed)
    })
}

/// The verdicts of the cycle with error bands that count interactions: the cycle is run with the config as
/// it is and `samples` times with every parameter of `bounds` somewhere between its bounds, all at once. A
/// band is the envelope of these runs, and `Band::share` says in how many of them the check passed.
///
/// The values are a Latin hypercube: the range of each parameter is cut into `samples` equal parts, each
/// part is used in exactly one run (at a random place inside it), and each parameter has its parts in a
/// random order of its own. So every parameter is spread evenly over its range however few the runs, and
/// reaches to within a `samples`-th of the range of both bounds. Pseudo-random from `seed`: the same call
/// gives the same bands.
///
/// What it does not do: put a parameter exactly on a bound (`verdict_bands` does), or search for the worst
/// corner (`verdict_worst` does). With n parameters there are 2^n corners, and a few dozen runs meet none of
/// them: a check that fails only with several values near their bounds at once can pass every sample.
pub fn verdict_bands_sampled(
    entry: &MachineEntry,
    cfg: &Config,
    bounds: &[(String, f64, f64)],
    samples: usize,
    seed: u64,
) -> Result<Vec<Band>, ConfigError> {
    if samples == 0 {
        return Err(ConfigError::Invalid("samples".into()));
    }
    let resolved = &crate::catalog::resolve(entry, cfg)?;
    let (bounds, cfg) = (&followed(cfg, resolved, bounds), resolved);
    let rows = sampled(bounds, samples, seed);
    envelope(entry, cfg, samples, |run| {
        let mut changed = cfg.clone();
        for ((path, ..), value) in bounds.iter().zip(&rows[run]) {
            set_bounded(&mut changed, path, *value)?;
        }
        Ok(changed)
    })
}

/// The Latin hypercube of `verdict_bands_sampled`: per run a value of each of `bounds`.
pub(crate) fn sampled(bounds: &[(String, f64, f64)], samples: usize, seed: u64) -> Vec<Vec<f64>> {
    let mut random = sim_core::testkit::Noise(seed);
    let columns: Vec<Vec<f64>> = bounds
        .iter()
        .map(|(_, low, high)| {
            let mut values: Vec<f64> = (0..samples)
                .map(|part| low + (high - low) * (part as f64 + random.uniform()) / samples as f64)
                .collect();
            for i in (1..samples).rev() {
                values.swap(i, (random.uniform() * (i + 1) as f64) as usize);
            }
            values
        })
        .collect();
    (0..samples).map(|run| columns.iter().map(|values| values[run]).collect()).collect()
}

/// The worst combination of the bounds found for one verdict: the verdict as judged there, and per parameter of the
/// bounds (in their order) whether it is at its high bound (`Some(true)`), its low one (`Some(false)`) or as
/// configured (`None`: where a run with one parameter alone at a bound, or the config as it is, was the worst).
#[derive(Debug, Clone, PartialEq)]
pub struct Worst {
    pub verdict: Verdict,
    pub high: Vec<Option<bool>>,
}

/// How many passes of flipping one parameter at a time `verdict_worst` makes at most.
pub const WORST_PASSES: usize = 3;

/// How bad a verdict is: how far its value is beyond its limit, or how much room it leaves below as a negative
/// number (for the checks of `AT_LEAST` the value has to stay above its limit). The margin and not the value,
/// because some limits are bounded themselves (the DC link's capacitance and threshold): a corner that raises the
/// threshold raises the highest voltage too, but leaves more room.
///
/// Not so "dc-link-energy": it fails only where the braking resistor is needed and has no rating, and with a resistor
/// the link fills up to its room at every corner that brakes hard (the margin is 0 at all of them). It is ranked by the
/// energy in the capacitors, any failing run above any passing one.
pub(super) fn badness(v: &Verdict) -> f64 {
    let bad = match v.check {
        // J: no braking stores a gigajoule.
        "dc-link-energy" => v.value + if v.ok { 0.0 } else { 1e9 },
        _ if AT_LEAST.contains(&v.check) => v.limit - v.value,
        _ => v.value - v.limit,
    };
    // A result that is no number is the worst there is, not the best a comparison can make of it.
    if bad.is_nan() { f64::INFINITY } else { bad }
}

/// A search for the worst combination of the uncertain parameters, per verdict. With n parameters the bounds have
/// 2^n corners, too many to run; the search looks at few of them:
///
/// 1. The cycle with each parameter alone at its low and its high bound (as `verdict_bands`, 2 n runs).
/// 2. Per verdict the corner where each parameter is at the bound that made that verdict worse alone (a parameter
///    that moved it not at all goes to its high bound). Where the verdict is a sum of effects that do not depend on
///    each other (a monotone function of each parameter), this is the worst corner.
/// 3. Up to `WORST_PASSES` passes per verdict: from its corner every parameter that moved the verdict alone is
///    flipped to its other bound, one at a time; the flips that made it worse are taken together, and the worse of
///    that corner and the best single flip becomes the corner, if it is worse than before. The search ends when a
///    pass finds nothing worse. This catches parameters whose sign changes with the others (interactions).
///
/// The same corner is run once for all verdicts that land on it, and the runs share the processors. What is
/// reported per verdict is the worst value it took in any run, the runs of step 1 included, with where the parameters
/// were: never better than `verdict_bands`. Returns the
/// verdicts in the order they came up (as `verdict_bands`) and the number of cycles simulated.
///
/// It is a search, not a proof: a verdict that is worst at a corner which no single flip from the sign corner
/// leads to, or inside the bounds and not at a corner at all (a resonance hit by a stiffness between its bounds),
/// can be missed. `verdict_bands_sampled` looks inside.
pub fn verdict_worst(
    entry: &MachineEntry,
    cfg: &Config,
    bounds: &[(String, f64, f64)],
) -> Result<(Vec<Worst>, usize), ConfigError> {
    verdict_worst_and_bands(entry, cfg, bounds).map(|(worst, _, runs)| (worst, runs))
}

/// `verdict_worst`, and `verdict_bands` of the same bounds from the runs the search starts with, which are those of the
/// bands (the config as it is, then each parameter at its low and at its high bound): the bands cost no cycle more.
pub fn verdict_worst_and_bands(
    entry: &MachineEntry,
    cfg: &Config,
    bounds: &[(String, f64, f64)],
) -> Result<(Vec<Worst>, Vec<Band>, usize), ConfigError> {
    worst_search(entry, cfg, bounds, &[], &|_| false)
}

/// `verdict_worst_and_bands`, started from the worst corners `from` found for another config with the same bounds (the
/// optimiser's previous step): per verdict, where `from` has one, its corner (a parameter it left as configured at the
/// sign corner's bound) is run beside the sign corner, and the worse of the two starts the passes. And the search ends
/// after the first batch of runs in which a verdict `stop` picks out came up: the worst it reports is then only what was
/// found so far (enough to say that a check fails).
pub(super) fn worst_search(
    entry: &MachineEntry,
    cfg: &Config,
    bounds: &[(String, f64, f64)],
    from: &[Worst],
    stop: &(dyn Fn(&Verdict) -> bool + Sync),
) -> Result<(Vec<Worst>, Vec<Band>, usize), ConfigError> {
    let resolved = &crate::catalog::resolve(entry, cfg)?;
    let (bounds, cfg) = (&followed(cfg, resolved, bounds), resolved);
    let n = bounds.len();
    let set = |cfg: &mut Config, i: usize, high: bool| {
        set_bounded(cfg, &bounds[i].0, if high { bounds[i].2 } else { bounds[i].1 })
    };
    // Run 0 is the config as it is, then each parameter at its low and at its high bound.
    let alone = judge_each(entry, true, 2 * n + 1, |run| {
        let mut changed = cfg.clone();
        if run > 0 {
            set(&mut changed, (run - 1) / 2, run % 2 == 0)?;
        }
        Ok(changed)
    });
    let bands = bands_of(alone.clone())?;
    let alone = alone.into_iter().collect::<Result<Vec<_>, _>>()?;
    let mut ids: Vec<(&'static str, Option<usize>)> = Vec::new();
    for v in alone.iter().flatten() {
        if !ids.contains(&(v.check, v.motor)) {
            ids.push((v.check, v.motor));
        }
    }
    // How bad a verdict is in a run; a run in which it did not come up counts as the best.
    let bad = |run: &[Verdict], id: (&str, Option<usize>)| {
        run.iter().find(|v| (v.check, v.motor) == id).map_or(f64::NEG_INFINITY, badness)
    };
    let mut corners: Vec<Vec<bool>> = ids
        .iter()
        .map(|&id| (0..n).map(|i| bad(&alone[2 * i + 2], id) >= bad(&alone[2 * i + 1], id)).collect())
        .collect();
    let moves: Vec<Vec<usize>> = ids
        .iter()
        .map(|&id| (0..n).filter(|&i| bad(&alone[2 * i + 2], id) != bad(&alone[2 * i + 1], id)).collect())
        .collect();

    // The previous worst corners, where there are any: a parameter left as configured there takes the sign corner's bound.
    let warm: Vec<Option<Vec<bool>>> = ids
        .iter()
        .zip(&corners)
        .map(|(&id, sign)| {
            let w = from.iter().find(|w| (w.verdict.check, w.verdict.motor) == id && w.high.len() == n)?;
            Some(w.high.iter().zip(sign).map(|(h, s)| h.unwrap_or(*s)).collect())
        })
        .collect();

    let mut seen: std::collections::HashMap<Vec<bool>, Vec<Verdict>> = std::collections::HashMap::new();
    let mut runs = alone.len();
    let mut stopped = alone.iter().flatten().any(stop);
    // Runs the corners not run before; whether one of them has a verdict `stop` picks out.
    let mut run_corners = |wanted: Vec<Vec<bool>>,
                           seen: &mut std::collections::HashMap<Vec<bool>, Vec<Verdict>>|
     -> Result<bool, ConfigError> {
        let mut new: Vec<Vec<bool>> = Vec::new();
        for corner in wanted {
            if !seen.contains_key(&corner) && !new.contains(&corner) {
                new.push(corner);
            }
        }
        let judged = judge_each(entry, false, new.len(), |k| {
            let mut changed = cfg.clone();
            for (i, high) in new[k].iter().enumerate() {
                set(&mut changed, i, *high)?;
            }
            Ok(changed)
        });
        runs += new.len();
        let mut hit = false;
        for (corner, verdicts) in new.into_iter().zip(judged) {
            let verdicts = verdicts?;
            hit |= verdicts.iter().any(stop);
            seen.insert(corner, verdicts);
        }
        Ok(hit)
    };
    if !stopped {
        stopped = run_corners(corners.iter().cloned().chain(warm.iter().flatten().cloned()).collect(), &mut seen)?;
        for (k, warm) in warm.into_iter().enumerate() {
            if let Some(warm) = warm.filter(|w| bad(&seen[w], ids[k]) > bad(&seen[&corners[k]], ids[k])) {
                corners[k] = warm;
            }
        }
    }
    let flipped = |corner: &[bool], flips: &[usize]| {
        let mut out = corner.to_vec();
        for &i in flips {
            out[i] = !out[i];
        }
        out
    };
    for _ in 0..WORST_PASSES {
        if stopped {
            break;
        }
        let singles: Vec<Vec<bool>> = (0..ids.len())
            .flat_map(|k| moves[k].iter().map(|&i| flipped(&corners[k], &[i])).collect::<Vec<_>>())
            .collect();
        if run_corners(singles, &mut seen)? {
            break;
        }
        // Per verdict the flips that made it worse, and all of them together.
        let worse: Vec<Vec<usize>> = (0..ids.len())
            .map(|k| {
                moves[k]
                    .iter()
                    .copied()
                    .filter(|&i| bad(&seen[&flipped(&corners[k], &[i])], ids[k]) > bad(&seen[&corners[k]], ids[k]))
                    .collect()
            })
            .collect();
        stopped = run_corners(
            (0..ids.len()).filter(|&k| worse[k].len() > 1).map(|k| flipped(&corners[k], &worse[k])).collect(),
            &mut seen,
        )?;
        let mut changed = false;
        for k in 0..ids.len() {
            let candidates = worse[k]
                .iter()
                .map(|&i| flipped(&corners[k], &[i]))
                .chain((worse[k].len() > 1).then(|| flipped(&corners[k], &worse[k])));
            if let Some(best) = candidates.max_by(|a, b| bad(&seen[a], ids[k]).total_cmp(&bad(&seen[b], ids[k]))) {
                corners[k] = best;
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }
    // Per verdict the worst it was in any run: at a corner, or with one parameter at a bound or none (so that the worst
    // is never better than `verdict_bands` reports).
    let alone_at = |run: usize| -> Vec<Option<bool>> {
        (0..n).map(|i| (run > 0 && (run - 1) / 2 == i).then_some(run.is_multiple_of(2))).collect()
    };
    let worst = ids
        .iter()
        .filter_map(|&id| {
            let corners = seen.iter().map(|(corner, run)| (corner.iter().map(|&h| Some(h)).collect::<Vec<_>>(), run));
            let candidates = corners.chain(alone.iter().enumerate().map(|(r, run)| (alone_at(r), run)));
            let (high, run) =
                candidates.max_by(|a, b| bad(a.1, id).total_cmp(&bad(b.1, id)).then_with(|| b.0.cmp(&a.0)))?;
            let verdict = run.iter().find(|v| (v.check, v.motor) == id)?.clone();
            Some(Worst { verdict, high })
        })
        .collect();
    Ok((worst, bands, runs))
}

/// Keys of `[ratings]` that are a choice of how to judge, not uncertain data of the machine, with a range of their own
/// that 20 % either way leaves: the reliability of the life estimates (90 to 99.95 %, `verdicts` refuses 72 and 108).
const NOT_MACHINE_DATA: [&str; 1] = ["ratings.bearing_reliability_percent"];

/// What one parameter does to the cycle when it is lower and when it is higher than in the config.
#[derive(Debug, Clone)]
pub struct Sensitivity {
    pub path: String,
    pub value: f64,
    /// The low and the high value the cycle was run with.
    pub bounds: (f64, f64),
    pub low: CycleLoad,
    pub high: CycleLoad,
}

impl Sensitivity {
    /// Relative change of the peak torque and the RMS torque (each of the motor it changes most) and of the
    /// cycle time, at the low and at the high value: [peak low, peak high, RMS low, RMS high, time low, time high].
    pub fn changes(&self, nominal: &CycleLoad) -> [f64; 6] {
        let change = |a: f64, b: f64| if b.abs() > 1e-12 { a / b - 1.0 } else { 0.0 };
        let per_motor = |load: &CycleLoad, pick: fn(&MotorLoad) -> f64| -> f64 {
            load.motors
                .iter()
                .zip(&nominal.motors)
                .map(|(m, n)| change(pick(m), pick(n)))
                .fold(0.0, |a: f64, b| if b.abs() > a.abs() { b } else { a })
        };
        [
            per_motor(&self.low, |m| m.peak_torque),
            per_motor(&self.high, |m| m.peak_torque),
            per_motor(&self.low, |m| m.rms_torque),
            per_motor(&self.high, |m| m.rms_torque),
            change(self.low.duration, nominal.duration),
            change(self.high.duration, nominal.duration),
        ]
    }

    /// The largest of these changes: how much the results depend on this parameter. Front ends rank by it.
    pub fn strength(&self, nominal: &CycleLoad) -> f64 {
        self.changes(nominal).iter().fold(0.0, |a: f64, b| a.max(b.abs()))
    }
}

/// The cycle with the config as it is, and with each of `paths` at a low and at a high value, one at a
/// time: the bounds the config gives the parameter (see `bounds`), or the value scaled by 1 - delta and
/// by 1 + delta where it gives none. Shows which of the uncertain parameters the results depend on, and
/// so which are worth measuring. A parameter of value 0 without bounds (nothing to scale), one that is not a number, whose changed value the machine
/// refuses, or that only an effect that is off uses (see `bounds`), is left out, and so are the analysis' own choices
/// in `NOT_MACHINE_DATA`.
pub fn sensitivity(
    entry: &MachineEntry,
    cfg: &Config,
    paths: &[String],
    delta: f64,
) -> Result<(CycleLoad, Vec<Sensitivity>), ConfigError> {
    let cfg = &crate::catalog::resolve(entry, cfg)?;
    let configured = bounds(cfg)?;
    let run = |cfg: &Config| -> Option<CycleLoad> { analyse_cycle_with(&mut Sim::new(entry, cfg).ok()?, false).ok() };
    // (path, value, low, high) of each parameter that is varied; the runs are independent and share the processors.
    let varied: Vec<(&String, f64, (f64, f64))> = paths
        .iter()
        .filter(|path| !effect_off(cfg, path) && !NOT_MACHINE_DATA.contains(&path.as_str()))
        .filter_map(|path| {
            let value = cfg.f64(path).ok()?;
            let bound = configured.iter().find(|b| b.0 == *path).map(|b| (b.1, b.2));
            // A value of 0 scaled by 1 -+ delta stays 0: without a range of its own it is not varied (left out).
            if bound.is_none() && value == 0.0 {
                return None;
            }
            Some((path, value, bound.unwrap_or((value * (1.0 - delta), value * (1.0 + delta)))))
        })
        .collect();
    // Run 0 is the config as it is, then each parameter at its low and at its high value.
    let mut runs = on_all_cores(2 * varied.len() + 1, |k| {
        if k == 0 {
            return configured_cycle(entry, cfg).ok().map(|load| (*load).clone());
        }
        let (path, _, bounds) = varied[(k - 1) / 2];
        let mut changed = cfg.clone();
        set_bounded(&mut changed, path, if k % 2 == 1 { bounds.0 } else { bounds.1 }).ok()?;
        run(&changed)
    })
    .into_iter();
    let nominal = runs.next().flatten().ok_or_else(|| ConfigError::Invalid("cycle".into()))?;
    let mut out = Vec::new();
    for (path, value, bounds) in varied {
        if let (Some(low), Some(high)) = (runs.next().flatten(), runs.next().flatten()) {
            out.push(Sensitivity { path: path.clone(), value, bounds, low, high });
        }
    }
    Ok((nominal, out))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The bands table showed a check that only a run at a bound brought up (a crane's
    /// "thermal-cycle-repeat", where one bound's warm start did not converge) with that run's value, limit and FAIL in
    /// the columns of the config as it is, and only the nominal limit of a limit with bounds of its own (a track of
    /// movers' guide load). Run 0 is the config as it is.
    #[test]
    fn a_band_says_whether_the_nominal_run_had_it_and_how_far_its_limit_moved() {
        use super::{Verdict, bands_of};
        let v = |check, value, limit, ok| Verdict { check, motor: None, value, limit, ok };
        let runs = vec![
            Ok(vec![v("guide-load", 900.0, 1000.0, true)]),
            Ok(vec![v("guide-load", 950.0, 800.0, false), v("thermal-cycle-repeat", 0.5885, 0.1, false)]),
            Ok(vec![v("guide-load", 850.0, 1200.0, true)]),
        ];
        let bands = bands_of(runs).unwrap();
        let (guide, repeat) = (&bands[0], &bands[1]);
        assert!(guide.nominal && !repeat.nominal);
        assert_eq!((guide.limit_low, guide.limit_high), (800.0, 1200.0));
        assert_eq!((guide.verdict.limit, guide.low, guide.high, guide.ok), (1000.0, 850.0, 950.0, false));
        assert_eq!((repeat.low, repeat.high, repeat.ok), (0.5885, 0.5885, false));
    }

    /// The stall current is the motor-s1 verdict's (k_t I_0) whether or not effects.iron_loss is on, so a bound on it
    /// is not dropped as "used by an effect that is off".
    #[test]
    fn a_stall_current_bound_is_used_without_iron_loss() {
        let cfg = Config::parse("format_version = 1\n[effects]\niron_loss = false\n").unwrap();
        assert!(!effect_off(&cfg, "motor.stall_current_a"));
    }

    /// A verdict whose value is NaN is the worst a search can find, from above and from below: its badness is infinite,
    /// beyond any honest failure (as NaN it would compare as neither worse nor better).
    #[test]
    fn a_nan_verdict_is_the_worst_badness() {
        let over = at_most("motor-peak", Some(0), 3.0, 1.0);
        for v in [at_most("motor-peak", Some(0), f64::NAN, 1.0), at_least("guide-life", None, f64::NAN, 20000.0)] {
            assert_eq!(badness(&v), f64::INFINITY, "{}", v.check);
            assert!(badness(&v) > badness(&over));
        }
    }
}
