//! The search for the fastest cycle that passes, its energy against its time, and the lifts over obstacles.

use super::*;
use crate::sim::Sim;
use sim_core::{Config, ConfigError, Machine, MachineEntry};

/// A cycle made faster: the cycle before and after, the settings that changed (path, before, after) and
/// the number of cycles that were simulated on the way. Where the optimiser changed the cycle's geometry, `changes`
/// has the whole new cycle as the entry "cycle.segment" (TOML, for `Config::set_text`), and `lifts` says what changed.
/// `runs` counts the search's cycles, the sweep of `OptimiseOptions::pareto` among them; the bands' are in `robust`.
#[derive(Debug, Clone)]
pub struct Optimised {
    pub before: CycleLoad,
    pub after: CycleLoad,
    pub changes: Vec<(String, String, String)>,
    pub lifts: Vec<LiftChange>,
    /// The moves given a way round the obstacles before the search (`route::reroute_cycle`); `before` is the cycle
    /// with them, and `changes` has the whole new cycle from the one as configured.
    pub routes: Vec<crate::route::Rerouted>,
    pub runs: usize,
    /// With `OptimiseOptions::robust`: how the result stands in the error bands.
    pub robust: Option<Robust>,
    /// With `OptimiseOptions::pareto`: the settings run that passed every verdict and that no other one beats in cycle
    /// time, energy and peak utilisation at once, fastest first. Empty without.
    pub front: Vec<FrontPoint>,
}

/// What to optimise for: at most `max_runs` cycles in the search; `robust`: the result has to pass every verdict in the
/// error bands too (`verdict_bands`, one bound of `[bounds]` at a time), not only as configured; `pareto`: the
/// non-dominated set of cycle time, energy and peak utilisation (`Optimised::front`), with a sweep of slower settings;
/// `worst` (with `robust`): judged at the worst corner of all bounds at once (`verdict_worst`) instead of the bands.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OptimiseOptions {
    pub max_runs: usize,
    pub robust: bool,
    pub pareto: bool,
    pub worst: bool,
}

/// The fastest setting the search found on the verdicts as configured, judged in the error bands: its cycle time and
/// the checks it fails there (none where it passes); the checks the cycle as configured fails in the bands already,
/// which the result is not judged on (it cannot take back a margin the config does not have); how many accepted steps
/// the result went back from the fastest to the fastest one that passes the other checks in the bands; and the cycles
/// the bands took (2 n + 1 per setting judged, n the bounds). With `worst`, all of it at the worst corner instead: there
/// the search stops at the first batch of runs that fails a check judged on, so `nominal_fails` are the checks found
/// failing by then (not every one), and `runs` counts the worst-corner searches' cycles.
#[derive(Debug, Clone, PartialEq)]
pub struct Robust {
    pub nominal_duration: f64,
    pub nominal_fails: Vec<&'static str>,
    pub excused: Vec<&'static str>,
    pub steps_back: usize,
    pub runs: usize,
    pub worst: bool,
}

/// A setting on the energy-against-time front: cycle time (s), energy per cycle from the supply (`supply_energy`, J),
/// the highest utilisation of any motor's torque-speed curve (`MotorLoad::utilisation`), and the setting: factors on the
/// axes' speed, acceleration and jerk, corner blending and input shaping. The lifts are not shown.
#[derive(Debug, Clone, PartialEq)]
pub struct FrontPoint {
    pub duration: f64,
    pub energy: f64,
    pub utilisation: f64,
    pub factors: [f64; 3],
    pub blending: bool,
    pub shaping: bool,
}

/// The energy a cycle takes from the supply, J: what goes through the DC links (`link_energy`) and what the drives' own
/// electronics turn to heat meanwhile (`electrics::drive_losses`, the same as the cabinet's). What else hangs on the
/// supply (`wiring.other_power_w`) is not in it.
pub fn supply_energy(cfg: &Config, load: &CycleLoad) -> f64 {
    // A config whose losses cannot be read has no energy that would pass.
    let drives = crate::electrics::drive_losses(cfg, &load.motors).unwrap_or(f64::NAN);
    link_energy(cfg, load) + drives * load.duration
}

/// The energy the DC links take from the supply over a cycle, J: what the drives drew less what they fed back, plus what the
/// braking resistor burned of what they fed back (with the DC link simulated; a shared one counted once). What the capacitors
/// hold more at the end than at the start counts as fed back. With the DC link simulated also what the bleeders took
/// out of it and the line module's own loss (`line_loss`). The DC link's balance, drawn - fed = net + burned + bleeders
/// (+ what the capacitors gain), makes this the energy drawn from the line less what the mains got back.
pub fn link_energy(cfg: &Config, load: &CycleLoad) -> f64 {
    let net: f64 = load.motors.iter().map(|m| m.energy_in - m.energy_regenerated).sum();
    let burned: f64 = links(cfg, load).iter().map(|m| m.resistor_energy).sum();
    if !cfg.bool("effects.dc_link").unwrap_or(false) {
        return net + burned;
    }
    let bled: f64 = load.motors.iter().map(|m| m.discharge_energy).sum();
    net + burned + bled + line_loss(cfg, load)
}

/// Every drive of a shared link reports the link's resistor and line module as its own.
fn links<'a>(cfg: &Config, load: &'a CycleLoad) -> &'a [MotorLoad] {
    let shared = cfg.bool("effects.shared_dc_link").unwrap_or(false);
    if shared { &load.motors[..load.motors.len().min(1)] } else { &load.motors }
}

/// What the line module (or an S210's rectifier) loses over a cycle, J, with the DC link simulated (else 0), by `effects.dc_link`'s
/// `ratings.line_module_efficiency` eta, of what it draws and of what it feeds back, each by itself: it draws `drawn / eta` from the line for the `drawn` it puts into the
/// DC link and gives the mains `eta * fed` of the `fed` it takes out (`effects.regenerative_supply`), so it loses
/// `(1/eta - 1) drawn + (1 - eta) fed`; with the load's `line_module_energy = drawn + fed` and `mains_energy = eta * fed`,
/// `fed = mains_energy / eta`. A shared link is counted once, with the shared config's efficiency; a link of its own with
/// its motor's (`catalog::motor_config`).
pub fn line_loss(cfg: &Config, load: &CycleLoad) -> f64 {
    if !cfg.bool("effects.dc_link").unwrap_or(false) {
        return 0.0;
    }
    let shared = cfg.bool("effects.shared_dc_link").unwrap_or(false);
    links(cfg, load)
        .iter()
        .map(|m| {
            let own = if shared { None } else { crate::catalog::motor_config(cfg, &m.id).ok() };
            let eta = own.as_ref().unwrap_or(cfg).positive("ratings.line_module_efficiency").unwrap_or(1.0);
            let fed = m.mains_energy / eta;
            (1.0 / eta - 1.0) * (m.line_module_energy - fed) + (1.0 - eta) * fed
        })
        .sum()
}

/// A motor's DC link room above the bus, J: 1/2 C (U_threshold^2 - U_bus^2) from its own `ratings.dc_link_capacitance_uf`
/// and `ratings.braking_threshold_v` and `drive.bus_voltage_v`; `None` without the capacitance or the threshold. The
/// verdict "dc-link-energy" and the run's tally (`LinkAccount`) both take it from here.
pub fn dc_link_room(cfg: &Config) -> Result<Option<f64>, ConfigError> {
    let rating = |key: &str| cfg.f64(&format!("ratings.{key}")).ok();
    let (Some(capacitance), Some(threshold)) = (rating("dc_link_capacitance_uf"), rating("braking_threshold_v")) else {
        return Ok(None);
    };
    let bus = cfg.f64("drive.bus_voltage_v")?;
    Ok(Some(0.5 * capacitance * 1e-6 * (threshold * threshold - bus * bus)))
}

/// The points that no other one beats: none other is as good in all three figures and better in one. Fastest first;
/// a point that is there twice is kept once.
pub fn non_dominated(points: &[FrontPoint]) -> Vec<FrontPoint> {
    let figures: Vec<Vec<f64>> = points.iter().map(|p| vec![p.duration, p.energy, p.utilisation]).collect();
    let mut front: Vec<FrontPoint> = non_dominated_indices(&figures).into_iter().map(|i| points[i].clone()).collect();
    front.sort_by(|a, b| a.duration.total_cmp(&b.duration));
    front
}

/// The indices of the rows of figures (each the same number of figures, lower better) that no other row beats: none
/// other is as good in every figure and better in one. A row that is there twice is kept once, the first; in the order
/// of the rows. For the optimiser's front (`non_dominated`) and the catalogue search's (`search::front`).
pub fn non_dominated_indices(figures: &[Vec<f64>]) -> Vec<usize> {
    let beats = |a: &[f64], b: &[f64]| a.iter().zip(b).all(|(x, y)| x <= y) && a != b;
    let mut front: Vec<usize> = Vec::new();
    for (i, p) in figures.iter().enumerate() {
        if !figures.iter().any(|q| beats(q, p)) && !front.iter().any(|&k| figures[k] == *p) {
            front.push(i);
        }
    }
    front
}

/// A lift, traverse and lower of the cycle that the optimiser changed: the three segments of the configured cycle
/// (counted from 0), the height of the traverse (the last axis) before and after, and the via points the path is rounded
/// through, where it took them (then the three segments are one: a path up, through the via points and down, see
/// `control::via_pieces`): one over the middle or over the nearest obstacle, or two per obstacle in the way, the height
/// profile (`lift_profiles`).
#[derive(Debug, Clone, PartialEq)]
pub struct LiftChange {
    pub segments: [usize; 3],
    pub before: f64,
    pub after: f64,
    pub via: Option<Vec<Vec<f64>>>,
    /// Where the lift's corners are rounded instead (`corners_m` of the segment, `control::lines_through`): the corner
    /// tolerance, its via points then none but the two corners at the lift's height.
    pub corners: Option<f64>,
}

/// A lift, traverse and lower of a configured cycle (`lifts`): segment `lift` goes from `from` straight along the last
/// axis to `height`, `traverse` along the other axes at that height, `lower` straight along the last axis to `to`.
/// `up` is the side (+1 or -1 on the last axis) both ends lie away from; `lowest` the height nearest them that keeps
/// `profile.min_clearance_m` to the farther of the two. `needed` is the lowest height at which the traverse keeps that
/// clearance to the obstacles as well (`over_obstacles`; `lowest` without obstacles in the way, the height as configured
/// where none clears them), `over` the pose on the traverse nearest to an obstacle there, where one raised it. `payload`:
/// whether the payload is on during the three segments.
struct Lift {
    segments: [usize; 3],
    from: Vec<f64>,
    to: Vec<f64>,
    height: f64,
    up: f64,
    lowest: f64,
    needed: f64,
    over: Option<Vec<f64>>,
    profile: Option<Vec<Vec<f64>>>,
    payload: bool,
}

/// The lifts of a cycle: three segments in a row (round the end of the cycle too) of which the first moves along the
/// last axis only, away from both the start and the end of the three, the second along the other axes only, at that
/// height, and the third along the last axis only. The first two neither dwell nor change the payload, none has via
/// points. A lift already as low as the clearance allows is a lift all the same (it can still be rounded).
fn lifts(cfg: &Config, clearance: f64) -> Result<Vec<Lift>, ConfigError> {
    let segments = cfg.array("cycle.segment")?;
    let n = segments.len();
    let target = |i: usize| -> Option<Vec<f64>> {
        segments[i]
            .get("target")?
            .as_array()?
            .iter()
            .map(|v| v.as_float().or_else(|| v.as_integer().map(|i| i as f64)))
            .collect()
    };
    let plain = |i: usize| segments[i].get("via").is_none();
    let quiet = |i: usize| {
        segments[i].get("dwell_s").and_then(|d| d.as_float().or_else(|| d.as_integer().map(|i| i as f64))) == Some(0.0)
            && segments[i].get("payload") == segments[(i + n - 1) % n].get("payload")
    };
    let mut out = Vec::new();
    if n < 3 {
        return Ok(out);
    }
    for a in 0..n {
        let (b, c) = ((a + 1) % n, (a + 2) % n);
        let (Some(from), Some(lift), Some(traverse), Some(to)) =
            (target((a + n - 1) % n), target(a), target(b), target(c))
        else {
            continue;
        };
        let z = from.len().wrapping_sub(1);
        if from.len() < 2 || [&lift, &traverse, &to].iter().any(|p| p.len() != from.len()) {
            continue;
        }
        let along_z = |p: &[f64], q: &[f64]| p[..z] == q[..z] && p[z] != q[z];
        let height = lift[z];
        let up = (height - from[z]).signum();
        if !(along_z(&from, &lift)
            && traverse[z] == height
            && traverse[..z] != lift[..z]
            && along_z(&traverse, &to)
            && (height - to[z]).signum() == up)
        {
            continue;
        }
        if !(quiet(a) && quiet(b) && plain(a) && plain(b) && plain(c)) {
            continue;
        }
        let lowest = if up > 0.0 { from[z].max(to[z]) + clearance } else { from[z].min(to[z]) - clearance };
        // A clearance that is the lift as configured, but for rounding (0.05 + 0.3 is 0.35 and a bit), is that lift.
        let lowest = if (lowest - height).abs() < 1e-9 { height } else { lowest };
        // A lift that is lower than the clearance asks for as configured is left as it is.
        if up * (height - lowest) >= 0.0 {
            // The segments run with the payload as the one before left it, which `quiet` keeps.
            let payload = segments[a].get("payload").and_then(|p| p.as_bool()).unwrap_or(true);
            out.push(Lift {
                segments: [a, b, c],
                from,
                to,
                height,
                up,
                lowest,
                needed: lowest,
                over: None,
                profile: None,
                payload,
            });
        }
    }
    Ok(out)
}

/// The lowest height of a lift's traverse at which the machine's collision bodies keep `clearance` to the obstacles, at
/// rest at every millimetre of it (`collision::check_path`), with the pose nearest to an obstacle there where one raised
/// it above `lowest`. From `lowest`, the height is moved each time by what the clearance lacks (up) or has too much
/// (down, never below `lowest`) until it is the clearance to 1 nm. The bodies move with the last axis, so the clearance
/// changes by no more than the height: a box across the traverse is cleared in one step, to the clearance exactly. `None`
/// where 40 steps within the axis's range find no height that clears (a box beside the traverse that reaches above it).
fn over_obstacles(
    machine: &mut dyn sim_core::Machine,
    obstacles: &[sim_core::Obstacle],
    lift: &Lift,
    clearance: f64,
    axis: &sim_core::AxisInfo,
) -> Option<(f64, Option<Vec<f64>>)> {
    let z = lift.from.len() - 1;
    machine.set_payload_attached(lift.payload);
    let machine: &dyn sim_core::Machine = machine;
    let gap_at = |height: f64| {
        let at = |p: &[f64]| -> Vec<f64> { p[..z].iter().copied().chain([height]).collect() };
        let mut check = crate::collision::PlanCheck::default();
        crate::collision::check_path(machine, obstacles, &[at(&lift.from), at(&lift.to)], &mut check);
        (check.clearance, check.nearest)
    };
    let (mut height, mut best) = (lift.lowest, None::<(f64, Option<Vec<f64>>)>);
    for _ in 0..40 {
        let (gap, nearest) = gap_at(height);
        if gap >= clearance - 1e-9 && best.as_ref().is_none_or(|(b, _)| lift.up * (height - b) < 0.0) {
            best = Some((height, nearest));
        }
        // How far beyond `lowest` the next height is (on the side `up`): what it is now, plus what the clearance lacks.
        let next = lift.lowest + lift.up * (lift.up * (height - lift.lowest) + clearance - gap).max(0.0);
        if !gap.is_finite()
            || (gap - clearance).abs() <= 1e-9
            || next == height
            || !(axis.min..=axis.max).contains(&next)
        {
            break;
        }
        height = next;
    }
    best.map(|(height, nearest)| (height, if height == lift.lowest { None } else { nearest }))
}

/// The height profile of a lift over the obstacles in its way: per obstacle that raises the traverse (`over_obstacles`
/// with it alone), two via points at its own height, where the traverse at `lowest` begins and ends to come nearer to it
/// than `clearance` (looked at every millimetre, the collision bodies at rest with the payload as the lift carries it).
/// Obstacles whose stretches overlap are passed as one, at the higher of their heights. `None` with fewer than two such
/// stretches (one box: the lift at `needed`, as without a profile), or where an obstacle cannot be cleared.
fn profile(
    machine: &mut dyn sim_core::Machine,
    obstacles: &[sim_core::Obstacle],
    lift: &Lift,
    clearance: f64,
    axis: &sim_core::AxisInfo,
) -> Option<Vec<Vec<f64>>> {
    let z = lift.from.len() - 1;
    let at = |s: f64, height: f64| -> Vec<f64> {
        (0..z).map(|i| lift.from[i] + s * (lift.to[i] - lift.from[i])).chain([height]).collect()
    };
    let width = (0..z).map(|i| (lift.to[i] - lift.from[i]).powi(2)).sum::<f64>().sqrt();
    let steps = (width / 1e-3).ceil().max(1.0) as usize;
    let mut stretches: Vec<(f64, f64, f64)> = Vec::new();
    for one in obstacles.chunks(1) {
        let (height, over) = over_obstacles(machine, one, lift, clearance, axis)?;
        if over.is_none() {
            continue;
        }
        machine.set_payload_attached(lift.payload);
        let near = (0..=steps).map(|k| k as f64 / steps as f64).filter(|&s| {
            let mut check = crate::collision::PlanCheck::default();
            crate::collision::check_path(&*machine, one, &[at(s, lift.lowest)], &mut check);
            check.clearance < clearance - 1e-9
        });
        let (first, last) = near.fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), s| (a.min(s), b.max(s)));
        if first <= last {
            stretches.push((first, last, height));
        }
    }
    stretches.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut merged: Vec<(f64, f64, f64)> = Vec::new();
    for (first, last, height) in stretches {
        match merged.last_mut() {
            Some(m) if first <= m.1 => {
                (m.1, m.2) = (m.1.max(last), if lift.up > 0.0 { m.2.max(height) } else { m.2.min(height) })
            }
            _ => merged.push((first, last, height)),
        }
    }
    (merged.len() >= 2)
        .then(|| merged.iter().flat_map(|&(first, last, height)| [at(first, height), at(last, height)]).collect())
}

/// The points with the last axis moved by `by`.
fn raised(points: &[Vec<f64>], by: f64) -> Vec<Vec<f64>> {
    points
        .iter()
        .map(|p| p.iter().enumerate().map(|(i, x)| if i + 1 == p.len() { x + by } else { *x }).collect())
        .collect()
}

/// A lift's height profile (`profile`) and how far its points have to be raised (on the side `up`) for the planner's
/// spline through them to keep the clearance: the spline sags between the points, so they are raised by what the
/// planned path lacks and 1 um, three times at most. `None` where there is no profile or it still does not clear.
/// `planned`: the axes, the profile cycle and the path tolerance the planner times it with.
fn smoothed_profile(
    machine: &mut dyn sim_core::Machine,
    obstacles: &[sim_core::Obstacle],
    lift: &Lift,
    clearance: f64,
    planned: (&[sim_core::AxisInfo], f64, f64),
) -> Option<(Vec<Vec<f64>>, f64)> {
    let (axes, cycle, tolerance) = planned;
    let points = profile(machine, obstacles, lift, clearance, &axes[lift.from.len() - 1])?;
    let mut by = 0.0;
    for _ in 0..4 {
        let via = raised(&points, lift.up * by);
        let at = (lift.lowest, None);
        let gap = planned_clearance(axes, cycle, tolerance, lift, at, &via, (&mut *machine, obstacles, clearance))?;
        if gap >= clearance - 1e-9 {
            return Some((points, by));
        }
        by += clearance - gap + 1e-6;
    }
    None
}

/// Per lift of the cycle with two or more obstacles in its way (as the optimiser finds them, `optimise_cycle_with`): its
/// three segments, its height profile as `profile` builds it, and how far the optimiser raises those points for the
/// planned spline through them to keep the clearance (`smoothed_profile`). Empty without obstacles; lifts with fewer
/// than two obstacles in the way, or whose profile does not clear, are left out.
pub fn lift_profiles(entry: &MachineEntry, cfg: &Config) -> Result<Vec<([usize; 3], Vec<Vec<f64>>, f64)>, ConfigError> {
    let mut probe = Sim::new(entry, cfg)?;
    let clearance = cfg.non_negative("profile.min_clearance_m")?;
    let (cycle, tolerance) = (cfg.positive("profile.cycle_s")?, cfg.non_negative("profile.path_tolerance_m")?);
    let (axes, obstacles) =
        (probe.machine.axes().to_vec(), crate::collision::swept(&probe.obstacles, true).into_owned());
    let mut out = Vec::new();
    for lift in lifts(cfg, clearance)?.iter().filter(|_| !obstacles.is_empty()) {
        let planned = (axes.as_slice(), cycle, tolerance);
        if let Some((points, by)) = smoothed_profile(probe.machine.as_mut(), &obstacles, lift, clearance, planned) {
            out.push((lift.segments, points, by));
        }
    }
    Ok(out)
}

/// The cycle with each lift at `heights` and, where `vias` has some, rounded through those via points, or where
/// `corners` has a tolerance, its two corners rounded within it (see `LiftChange`).
fn cycle_with(
    cfg: &Config,
    lifts: &[Lift],
    heights: &[f64],
    vias: &[Option<Vec<Vec<f64>>>],
    corners: &[Option<f64>],
) -> Result<toml::Value, ConfigError> {
    let mut segments = cfg.array("cycle.segment")?.clone();
    let number_list = |p: &[f64]| toml::Value::Array(p.iter().map(|x| toml::Value::Float(*x)).collect());
    let mut dropped = Vec::new();
    for (((lift, &height), via), corner) in lifts.iter().zip(heights).zip(vias).zip(corners) {
        let [a, b, c] = lift.segments;
        let at_height = |p: &[f64]| {
            let mut p = p.to_vec();
            *p.last_mut().unwrap_or(&mut 0.0) = height;
            p
        };
        match via {
            None => {
                for i in [a, b] {
                    let old = segments[i].get("target").and_then(|t| t.as_array()).cloned().unwrap_or_default();
                    let pose: Vec<f64> =
                        old.iter().filter_map(|v| v.as_float().or_else(|| v.as_integer().map(|i| i as f64))).collect();
                    if let Some(t) = segments[i].as_table_mut() {
                        t.insert("target".into(), number_list(&at_height(&pose)));
                    }
                }
            }
            Some(points) => {
                let via = toml::Value::Array(
                    std::iter::once(at_height(&lift.from))
                        .chain(points.iter().cloned())
                        .chain([at_height(&lift.to)])
                        .map(|p| number_list(&p))
                        .collect(),
                );
                if let Some(t) = segments[c].as_table_mut() {
                    t.insert("via".into(), via);
                    if let Some(corner) = corner {
                        t.insert("corners_m".into(), toml::Value::Float(*corner));
                    }
                }
                dropped.extend([a, b]);
            }
        }
    }
    let kept = segments.into_iter().enumerate().filter(|(i, _)| !dropped.contains(i)).map(|(_, s)| s).collect();
    Ok(toml::Value::Array(kept))
}

/// Whether the path of a lift rounded through `via` keeps its clearance: every planned pose that lies between the two
/// ends along the other axes is at `lowest` or beyond, less the path tolerance the transition curves may use; and where
/// there are obstacles, the machine's collision bodies keep `clearance` to them along the whole path, at rest at each
/// planned pose (`collision::check_path`).
fn clears(
    axes: &[sim_core::AxisInfo],
    cycle: f64,
    tolerance: f64,
    lift: &Lift,
    height: (f64, Option<f64>),
    via: &[Vec<f64>],
    bodies: (&mut dyn sim_core::Machine, &[sim_core::Obstacle], f64),
) -> bool {
    let clearance = bodies.2;
    planned_clearance(axes, cycle, tolerance, lift, height, via, bodies).is_some_and(|gap| gap >= clearance - 1e-9)
}

/// The least clearance to the obstacles of the planned path of a lift rounded through `via` (infinite without
/// obstacles); `None` where it is not planned or comes nearer to pick and place than `lowest` (see `clears`). `height`:
/// the lift's, and the corner tolerance where its corners are rounded (lines through the via points,
/// `control::lines_through`) instead of a curve through them.
fn planned_clearance(
    axes: &[sim_core::AxisInfo],
    cycle: f64,
    tolerance: f64,
    lift: &Lift,
    (height, corner): (f64, Option<f64>),
    via: &[Vec<f64>],
    bodies: (&mut dyn sim_core::Machine, &[sim_core::Obstacle], f64),
) -> Option<f64> {
    let points = lift_path(axes, cycle, tolerance, lift, (height, corner), via)?;
    let (machine, obstacles, _) = bodies;
    if obstacles.is_empty() {
        return Some(f64::INFINITY);
    }
    machine.set_payload_attached(lift.payload);
    let mut check = crate::collision::PlanCheck::default();
    let poses: Vec<Vec<f64>> =
        std::iter::once(lift.from.clone()).chain(points.into_iter().map(|(_, pose)| pose)).collect();
    crate::collision::check_path(&*machine, obstacles, &poses, &mut check);
    Some(check.clearance)
}

/// The planned path of a lift rounded through `via` (or with its corners rounded, see `planned_clearance`), `None`
/// where it is not planned or comes nearer to pick and place than `lowest` (see `clears`).
fn lift_path(
    axes: &[sim_core::AxisInfo],
    cycle: f64,
    tolerance: f64,
    lift: &Lift,
    (height, corner): (f64, Option<f64>),
    via: &[Vec<f64>],
) -> Option<Vec<(f64, Vec<f64>)>> {
    let z = lift.from.len() - 1;
    let at_height = |p: &[f64]| {
        let mut p = p.to_vec();
        p[z] = height;
        p
    };
    let via: Vec<Vec<f64>> =
        std::iter::once(at_height(&lift.from)).chain(via.iter().cloned()).chain([at_height(&lift.to)]).collect();
    let (pieces, rounded) = match corner {
        Some(corner) => {
            (crate::control::lines_through(&via, &lift.to), crate::path::Tolerance { path: tolerance, corner })
        }
        None => (crate::control::via_pieces(&via, &lift.to), tolerance.into()),
    };
    let points = crate::path::plan(axes, &lift.from, &pieces, cycle, rounded, crate::path::ARC_SLACK).ok()?;
    let across: Vec<f64> = (0..z).map(|i| lift.to[i] - lift.from[i]).collect();
    let width = across.iter().map(|d| d * d).sum::<f64>();
    let above = points.iter().all(|(_, pose)| {
        let along = (0..z).map(|i| (pose[i] - lift.from[i]) * across[i]).sum::<f64>() / width;
        along <= 0.0 || along >= 1.0 || lift.up * (pose[z] - lift.lowest) >= -tolerance - 1e-9
    });
    above.then_some(points)
}

/// Shortens the cycle of a config without breaking a verdict. Tries corner blending, then raises speed,
/// acceleration and jerk of all axes together in steps for as long as the cycle gets shorter and every
/// verdict of `verdicts` still passes, among them the settling tolerance, so a faster move that leaves
/// the tool swinging at the pick does not count. Input shaping makes no cycle shorter by itself (every
/// stop waits one period of the shaper), so it is tried where it can help: a faster setting that fails
/// on "settling" alone is run again with the shaper, and with the shaper following the pose where the
/// machine reports a resonance, and is taken if it then passes and is shorter. A setting with the shaper that still
/// fails on "settling" alone is run again with a second shaper convolved with it, at `profile.shaper2_frequency_hz`
/// where the config has one, else at the machine's second mode at the start pose (`Machine::modes`), else at the one
/// resonance it reports there where that is more than 10 % off the first shaper's frequency (no second shaper is tried
/// where none of these is). Where a shaper is on already,
/// switching it off is tried too. Simulates at most `max_runs` cycles.
///
/// The geometry of the cycle is a variable too. Each lift, traverse and lower (see `lifts`) is tried first with all
/// lifts as low as `profile.min_clearance_m` allows (that far beyond the farther of pick and place), then each alone at
/// that height and halfway down to it. Last, once no other step helps, the corners of a lift are rounded: the three
/// segments become one path up to the lift height, through a via point and down (`control::via_pieces`, timed by the
/// path planner with the transition curves of `profile.path_tolerance_m`), the via point at the middle and a half, a
/// quarter and an eighth of the width above the lift height; then moved by an eighth and a thirty-second of the width
/// along each axis, or the rounding dropped. A via point whose planned path comes nearer to pick and place than the
/// clearance between them is not run. Where the config has obstacles, a setting whose run comes nearer to one than the
/// clearance fails the verdict "collision" and is not taken; the cycle as configured is refused if it does, unless a move
/// of it is blocked by the obstacles: then `route::reroute_candidates` gives ways round them, tried in turn.
///
/// A search by trial, not a proof of the optimum: it stops at the first setting from which no single step
/// is an improvement. Judged on the verdicts as configured, at most `max_runs` cycles: `optimise_cycle_with` for the
/// error bands and the energy front.
pub fn optimise_cycle(entry: &MachineEntry, cfg: &Config, max_runs: usize) -> Result<Optimised, ConfigError> {
    optimise_cycle_with(entry, cfg, &OptimiseOptions { max_runs, robust: false, pareto: false, worst: false })
}

/// The fastest of the steps 1 to `top` that passes, judged by `pass` from the fastest down and the first that passes
/// taken; `None` where none does (step 0, the cycle as configured, passes by definition and is not judged). Pass and fail
/// need not follow the steps (a faster step may pass where a slower one fails), so no step above the result is left out:
/// the cost is one judgement per step above the result and the result's own, never more than a bisection followed by
/// judging the steps above its result would take.
fn fastest_passing<T, E>(
    top: usize,
    mut pass: impl FnMut(usize) -> Result<Option<T>, E>,
) -> Result<Option<(usize, T)>, E> {
    for k in (1..=top).rev() {
        if let Some(passed) = pass(k)? {
            return Ok(Some((k, passed)));
        }
    }
    Ok(None)
}

/// The second input shaper's frequency the cycle optimiser tries (Hz) with the plan at `pose`: `profile.shaper2_frequency_hz`
/// where set (above 0); otherwise the second of the modes the shaper acts on (`Machine::sway_modes`: a crane's upper swing
/// with the hook block, not the load's bounce on its rope), or, where the machine tells only one, its resonance where
/// that is more than 10 % off `profile.shaper_frequency_hz`. `None`: no second shaper to try.
pub fn second_shaper_frequency(machine: &dyn Machine, pose: &[f64], cfg: &Config) -> Result<Option<f64>, ConfigError> {
    let (first, configured) =
        (cfg.positive("profile.shaper_frequency_hz")?, cfg.non_negative("profile.shaper2_frequency_hz")?);
    if configured > 0.0 {
        return Ok(Some(configured));
    }
    let second = machine.sway_modes(pose).get(1).map(|mode| mode.hz);
    Ok(second.or(machine.resonance_hz(pose).filter(|f| (f / first - 1.0).abs() > 0.1)))
}

/// `optimise_cycle`, and with `options.robust` a result that passes in the error bands: the fastest setting found is
/// judged with `verdict_bands` over the config's `[bounds]`; where it fails, the accepted steps of the search are gone
/// back one at a time, each judged in the bands, until one passes (2 n + 1 cycles each, n the bounds). With
/// `options.pareto`, every setting run that passes every verdict, and a sweep of slower ones from the result (its
/// acceleration and jerk, and all three limits, at 0.8, 0.6 and 0.4 times: six cycles more), give the front of cycle
/// time against energy and peak utilisation (`Optimised::front`).
///
/// Where the config has obstacles, a lift is lowered no further than its traverse keeps the clearance to them
/// (`over_obstacles`): a box under the traverse puts the lift at its top plus the clearance plus how far the machine's
/// lowest collision body reaches below the tool. A lift that an obstacle raises is tried rounded through a via point
/// over that obstacle as well, its ends at the clearance above pick and place; every via point's path is checked
/// against the obstacles before it runs.
///
/// With `options.worst` the accepted steps are judged at the worst corner from the fastest down (`fastest_passing`).
pub fn optimise_cycle_with(
    entry: &MachineEntry,
    cfg: &Config,
    options: &OptimiseOptions,
) -> Result<Optimised, ConfigError> {
    // A move that runs into an obstacle gets a way round it first (`route::reroute_candidates`, the fastest ways first):
    // the search goes on from the first cycle with ways that passes every verdict as configured.
    let sets = crate::route::reroute_candidates(entry, cfg)?;
    let mut refused = None;
    for set in &sets {
        match optimise_from(entry, cfg, options, Some(set)) {
            Err(e @ ConfigError::Part("error-cycle-fails-already", _)) => refused = Some(e),
            done => return done,
        }
    }
    match refused {
        Some(e) => Err(e),
        None => optimise_from(entry, cfg, options, None),
    }
}

/// `optimise_cycle_with` from `cfg`, or from the cycle of `routed` (a config with the ways round the obstacles and
/// which they are), the changes then told against `cfg`.
fn optimise_from(
    entry: &MachineEntry,
    cfg: &Config,
    options: &OptimiseOptions,
    routed: Option<&(Config, Vec<crate::route::Rerouted>)>,
) -> Result<Optimised, ConfigError> {
    let max_runs = options.max_runs;
    let as_configured = routed.map(|_| cfg.get("cycle.segment").cloned()).transpose()?;
    let routes = routed.map_or_else(Vec::new, |(_, routes)| routes.clone());
    let cfg = routed.map_or(cfg, |(config, _)| config);
    let mut probe = Sim::new(entry, cfg)?;
    let clearance = cfg.non_negative("profile.min_clearance_m")?;
    // A conveyor's cycle picks from the belt (`[conveyor]`), and a path runs in place of the cycle (`[path]`):
    // `[[cycle.segment]]` does not run, so its lifts are left.
    let conveyor = probe.control.conveyor().is_some() || probe.path.is_some();
    let mut lifts = if conveyor { Vec::new() } else { lifts(cfg, clearance)? };
    // How far a path may leave the given one: the larger of the path and the corner tolerance as configured. With a
    // `[path]` the search tries both at it (transition curves and corners rounded within it, `path::geometry`).
    let corner_s = cfg.non_negative("profile.corner_tolerance_m")?;
    let allowed = if probe.path.is_some() { cfg.non_negative("profile.path_tolerance_m")?.max(corner_s) } else { 0.0 };
    let (cycle_s, tolerance) = (cfg.positive("profile.cycle_s")?, cfg.non_negative("profile.path_tolerance_m")?);
    let axis_infos = probe.machine.axes().to_vec();
    let obstacles = crate::collision::swept(&probe.obstacles, true).into_owned();
    if !obstacles.is_empty() {
        for lift in &mut lifts {
            let axis = &axis_infos[lift.from.len() - 1];
            (lift.needed, lift.over) = over_obstacles(probe.machine.as_mut(), &obstacles, lift, clearance, axis)
                .unwrap_or((lift.height, None));
            let planned = (axis_infos.as_slice(), cycle_s, tolerance);
            lift.profile = smoothed_profile(probe.machine.as_mut(), &obstacles, lift, clearance, planned)
                .map(|(points, by)| raised(&points, lift.up * by));
        }
    }
    let resonance = probe.machine.resonance_hz(probe.control.planned_pos());
    let configured = cfg.non_negative("profile.shaper2_frequency_hz")?;
    let second_frequency = second_shaper_frequency(probe.machine.as_ref(), probe.control.planned_pos(), cfg)?;
    // In the axis's own unit: `axis.x.max_velocity_m_s`, `axis.c.max_velocity_rad_s` (with metres alone, a machine with an
    // axis in rad could not be built and its cycle was said to fail a verdict).
    let limits = ["max_velocity_{unit}_s", "max_acceleration_{unit}_s2", "max_jerk_{unit}_s3"];
    // A candidate: the factor on each of the three limits, the switches, and per lift its height and via point.
    #[derive(Clone, PartialEq)]
    struct Setting {
        factors: [f64; 3],
        blending: bool,
        shaping: bool,
        follows: bool,
        second: bool,
        heights: Vec<f64>,
        vias: Vec<Option<Vec<Vec<f64>>>>,
        /// Per lift whose corners are rounded (its via points the two corners alone): the corner tolerance.
        corners: Vec<Option<f64>>,
        /// `profile.path_tolerance_m` and `corner_tolerance_m`.
        tolerances: [f64; 2],
    }
    let build = |setting: &Setting| -> Result<Config, ConfigError> {
        let mut changed = cfg.clone();
        let [path, corner] = setting.tolerances;
        changed.set_text(&format!("profile.path_tolerance_m = {path:?}"))?;
        changed.set_text(&format!("profile.corner_tolerance_m = {corner:?}"))?;
        for axis in &axis_infos {
            for (limit, factor) in limits.iter().zip(setting.factors) {
                let path = format!("axis.{}.{}", axis.id, limit.replace("{unit}", axis.unit));
                changed.set_text(&format!("{path} = {:?}", cfg.positive(&path)? * factor))?;
            }
        }
        changed.set_text(&format!("effects.corner_blending = {}", setting.blending))?;
        changed.set_text(&format!("effects.input_shaping = {}", setting.shaping))?;
        changed.set_text(&format!("effects.shaper_follows_pose = {}", setting.follows))?;
        changed.set_text(&format!(
            "profile.shaper2_frequency_hz = {:?}",
            if setting.second { second_frequency.unwrap_or(0.0) } else { 0.0 }
        ))?;
        if setting.heights.iter().zip(&lifts).any(|(h, lift)| *h != lift.height)
            || setting.vias.iter().any(Option::is_some)
        {
            changed
                .set("cycle.segment", cycle_with(cfg, &lifts, &setting.heights, &setting.vias, &setting.corners)?)?;
        }
        Ok(changed)
    };
    let runs = std::cell::Cell::new(0usize);
    // Every setting run that passed every verdict, for the front.
    let passed = std::cell::RefCell::new(Vec::<FrontPoint>::new());
    // The cycle of a setting, the checks it fails, and its point of the front where it fails none; if it runs. Touches
    // nothing shared, so that settings can run side by side.
    let evaluate = |setting: &Setting| -> Option<(CycleLoad, Vec<&'static str>, Option<FrontPoint>)> {
        let changed = build(setting).ok()?;
        let mut sim = Sim::new(entry, &changed).ok()?;
        let load = analyse_cycle_with(&mut sim, false).ok()?;
        let failed: Vec<&'static str> =
            verdicts(&changed, &load).ok()?.iter().filter(|v| !v.ok).map(|v| v.check).collect();
        let point = failed.is_empty().then(|| {
            let utilisation = load.motors.iter().fold(0.0, |a: f64, m| a.max(m.utilisation));
            let (factors, blending, shaping) = (setting.factors, setting.blending, setting.shaping);
            FrontPoint {
                duration: load.duration,
                energy: supply_energy(&changed, &load),
                utilisation,
                factors,
                blending,
                shaping,
            }
        });
        Some((load, failed, point))
    };
    // A setting's run counted, and its point put on the front.
    let count = |result: Option<(CycleLoad, Vec<&'static str>, Option<FrontPoint>)>| {
        runs.set(runs.get() + 1);
        let (load, failed, point) = result?;
        passed.borrow_mut().extend(point);
        Some((load, failed))
    };
    let judged = |setting: &Setting| -> Option<(CycleLoad, Vec<&'static str>)> { count(evaluate(setting)) };
    let start = Setting {
        factors: [1.0; 3],
        blending: cfg.bool("effects.corner_blending")?,
        shaping: cfg.bool("effects.input_shaping")?,
        follows: cfg.bool("effects.shaper_follows_pose")?,
        second: configured > 0.0,
        heights: lifts.iter().map(|lift| lift.height).collect(),
        vias: vec![None; lifts.len()],
        corners: vec![None; lifts.len()],
        tolerances: [tolerance, corner_s],
    };
    let before = match judged(&start) {
        Some((load, failed)) if failed.is_empty() => load,
        Some((_, failed)) => {
            return Err(ConfigError::Part("error-cycle-fails-already", failed.join(", ")));
        }
        // Said by what stops it: the config (its own error), or the cycle that does not run (its key).
        None => {
            let changed = build(&start)?;
            let mut sim = Sim::new(entry, &changed)?;
            verdicts(&changed, &analyse_cycle_with(&mut sim, false).map_err(|e| sim.told(e))?)?;
            return Err(ConfigError::Invalid("the cycle as configured cannot be judged".into()));
        }
    };
    // The setting with the lifts the obstacles raised (where it changed them) higher by `lack`, their via points with them.
    let raised_by = |setting: &Setting, lack: f64| {
        let mut higher = setting.clone();
        for (k, lift) in
            lifts.iter().enumerate().filter(|(k, lift)| lift.over.is_some() && setting.heights[*k] != lift.height)
        {
            higher.heights[k] += lift.up * lack;
            for z in higher.vias[k].iter_mut().flatten().filter_map(|point| point.last_mut()) {
                *z += lift.up * lack;
            }
        }
        higher
    };
    let (mut best, mut best_load) = (start.clone(), before.clone());
    // The settings the search took, one after the other, each faster than the one before: where the robust result steps
    // back to.
    let mut accepted = vec![(start.clone(), before.clone())];
    let mut improved = true;
    while improved {
        improved = false;
        // The lifts lower, all at once and each alone, to the clearance and halfway there.
        let mut candidates = Vec::new();
        let lower = |setting: &Setting, k: usize, height: f64| {
            let mut lower = setting.clone();
            lower.heights[k] = height;
            lower
        };
        if lifts.iter().zip(&best.heights).filter(|(lift, h)| **h != lift.needed).count() > 1 {
            candidates.push(Setting { heights: lifts.iter().map(|lift| lift.needed).collect(), ..best.clone() });
        }
        for (k, lift) in lifts.iter().enumerate().filter(|(k, lift)| best.heights[*k] != lift.needed) {
            candidates.push(lower(&best, k, lift.needed));
            candidates.push(lower(&best, k, 0.5 * (best.heights[k] + lift.needed)));
        }
        candidates.push(Setting { blending: !best.blending, ..best.clone() });
        // A path's corners rounded and its transition curves laid within the deviation the config allows.
        for k in (0..2).filter(|&k| best.tolerances[k] < allowed) {
            let mut tolerances = best.tolerances;
            tolerances[k] = allowed;
            candidates.push(Setting { tolerances, ..best.clone() });
        }
        if best.shaping {
            candidates.push(Setting { shaping: false, ..best.clone() });
        }
        if best.second {
            candidates.push(Setting { second: false, ..best.clone() });
        }
        for i in 0..3 {
            for step in [1.5, 1.2] {
                let mut faster = best.clone();
                faster.factors[i] *= step;
                candidates.push(faster);
            }
        }
        // Rounded lifts: a via point to start with, or one moved, or none again.
        for (k, lift) in lifts.iter().enumerate() {
            let z = lift.from.len() - 1;
            let width = (0..z).map(|i| (lift.to[i] - lift.from[i]).powi(2)).sum::<f64>().sqrt();
            let with_via = |via: Option<Vec<Vec<f64>>>| {
                let mut out = best.clone();
                (out.vias[k], out.corners[k]) = (via, None);
                out
            };
            match &best.vias[k] {
                None => {
                    // The lift's two corners rounded, so that the curve starts at `lowest` on the way up and ends there
                    // on the way down: for a right angle it starts 16 / 3 of the tolerance before the corner
                    // (`path::round_corners`), so the tolerance is 3 / 16 of the height above `lowest`.
                    let above = lift.up * (best.heights[k] - lift.lowest);
                    if above > 0.0 {
                        let mut rounded = with_via(Some(Vec::new()));
                        rounded.corners[k] = Some(3.0 * above / 16.0);
                        candidates.push(rounded);
                    }
                    for above in [0.5, 0.25, 0.125] {
                        let mut via: Vec<f64> = (0..z).map(|i| 0.5 * (lift.from[i] + lift.to[i])).collect();
                        via.push(best.heights[k] + lift.up * above * width);
                        candidates.push(with_via(Some(vec![via])));
                    }
                    // Over the obstacle that raised the lift, the ends as low as pick and place allow.
                    for above in [0.0, 0.125] {
                        if let Some(over) = &lift.over {
                            let via =
                                over[..z].iter().copied().chain([lift.needed + lift.up * above * width]).collect();
                            candidates.push(Setting {
                                heights: lower(&best, k, lift.lowest).heights,
                                ..with_via(Some(vec![via]))
                            });
                        }
                    }
                    // The height profile over the obstacles in the way, the ends as low as pick and place allow.
                    if let Some(points) = &lift.profile {
                        candidates.push(Setting {
                            heights: lower(&best, k, lift.lowest).heights,
                            ..with_via(Some(points.clone()))
                        });
                    }
                }
                // One via point is moved; a profile is kept or dropped.
                Some(points) => {
                    for via in points.iter().filter(|_| points.len() == 1) {
                        for step in [0.125, 1.0 / 32.0] {
                            for axis in 0..=z {
                                for sign in [-1.0, 1.0] {
                                    let mut moved = via.clone();
                                    moved[axis] += sign * step * width;
                                    candidates.push(with_via(Some(vec![moved])));
                                }
                            }
                        }
                    }
                    candidates.push(with_via(None));
                }
            }
        }
        // A via point whose path would come too near to pick and place, or to an obstacle, is not run.
        let machine = probe.machine.as_mut();
        candidates.retain(|c| {
            lifts.iter().enumerate().all(|(k, lift)| {
                c.vias[k].as_ref().is_none_or(|via| {
                    clears(
                        &axis_infos,
                        cycle_s,
                        tolerance,
                        lift,
                        (c.heights[k], c.corners[k]),
                        via,
                        (&mut *machine, &obstacles, clearance),
                    )
                })
            })
        });
        // A candidate's tries, at most `budget`, up to the first that is faster than `best` by more than 0.1 ms: its
        // own run, and where that only leaves the tool swinging its tries with the shaper right after it. They depend on
        // the candidate's own runs alone, so the candidates' tries can run side by side.
        let tries_of = |candidate: Setting, best: f64, budget: usize| {
            let mut done = Vec::new();
            let mut tries = std::collections::VecDeque::from([candidate]);
            let mut raised = 0;
            while let Some(setting) = tries.pop_front() {
                if done.len() >= budget {
                    break;
                }
                let result = evaluate(&setting);
                let Some((load, failed, _)) = &result else {
                    done.push((setting, result));
                    continue;
                };
                if failed.is_empty() && load.duration < best - 1e-4 {
                    done.push((setting, result));
                    break;
                }
                if !failed.is_empty() && failed.iter().all(|check| *check == "settling" || *check == "settling-angle") {
                    if !setting.shaping {
                        tries.push_back(Setting { shaping: true, follows: false, ..setting.clone() });
                        if resonance.is_some() {
                            tries.push_back(Setting { shaping: true, follows: true, ..setting.clone() });
                        }
                    } else if second_frequency.is_some() && !setting.second {
                        tries.push_back(Setting { second: true, ..setting.clone() });
                    }
                }
                // The lifts placed over the obstacles keep the clearance at rest; the run sways by some hundredths of a
                // millimetre (0.05 mm on the gantry). A setting that fails on that alone, by less than a millimetre, is
                // run again (twice at most) with those lifts higher by what the run lacked and 1 um.
                let lack = load.clearance.map_or(f64::INFINITY, |run| clearance - run + 1e-6);
                if *failed == ["collision"] && raised < 2 && lack < 1e-3 {
                    let higher = raised_by(&setting, lack);
                    if higher != setting {
                        raised += 1;
                        tries.push_back(higher);
                    }
                }
                done.push((setting, result));
            }
            done
        };
        // The candidates are taken in order, the first faster one accepted: a batch at a time, their tries then counted
        // in order as if they had run one after the other, those after the accepted one (or beyond `max_runs`)
        // dropped. The first candidate runs alone (it is often taken, and runs beside it would only slow it down), then
        // the batch doubles while candidates fail, up to one per processor. The result is the same with any batch.
        let (mut from, mut batch) = (0, 1);
        'candidates: while from < candidates.len() {
            let chunk = &candidates[from..(from + batch).min(candidates.len())];
            (from, batch) = (from + chunk.len(), (2 * batch).min(threads().max(1)));
            let budget = max_runs.saturating_sub(runs.get());
            let best_duration = best_load.duration;
            let tried = on_all_cores(chunk.len(), |i| tries_of(chunk[i].clone(), best_duration, budget));
            for (setting, result) in tried.into_iter().flatten() {
                if runs.get() >= max_runs {
                    break 'candidates;
                }
                let Some((load, failed)) = count(result) else { continue };
                if failed.is_empty() && load.duration < best_load.duration - 1e-4 {
                    accepted.push((setting.clone(), load.clone()));
                    (best, best_load, improved) = (setting, load, true);
                    break 'candidates;
                }
            }
        }
    }
    let mut robust = None;
    if options.robust && options.worst {
        let (mut corner_runs, last) = (0, accepted.len() - 1);
        // The checks a setting fails at the worst corner, the least clearance to the obstacles there, and its worst
        // corners. With `ignore`, the search stops at the first batch of runs that fails a check not in it.
        let mut at_worst = |setting: &Setting,
                            ignore: Option<&[&'static str]>,
                            from: &[Worst]|
         -> Result<(Vec<&'static str>, f64, Vec<Worst>), ConfigError> {
            let changed = build(setting)?;
            let stop = |v: &Verdict| ignore.is_some_and(|ignore| !v.ok && !ignore.contains(&v.check));
            let (worst, _, runs) = worst_search(entry, &changed, &bounds(&changed)?, from, &stop)?;
            corner_runs += runs;
            let least =
                worst.iter().find(|w| w.verdict.check == "collision").map_or(f64::INFINITY, |w| w.verdict.value);
            let mut out: Vec<&'static str> = worst.iter().filter(|w| !w.verdict.ok).map(|w| w.verdict.check).collect();
            out.sort();
            out.dedup();
            Ok((out, least, worst))
        };
        let (nominal_fails, _, mut from) = at_worst(&best, Some(&[]), &[])?;
        let excused = match (nominal_fails.is_empty(), last) {
            (true, _) => Vec::new(),
            (false, 0) => nominal_fails.clone(),
            (false, _) => at_worst(&accepted[0].0, None, &from)?.0,
        };
        let judged_on = |checks: &[&'static str]| -> Vec<&'static str> {
            checks.iter().copied().filter(|c| !excused.contains(c)).collect()
        };
        // Whether accepted step k passes what it is judged on at the worst corner, or with its lifts over the obstacles
        // higher by what the corner lacked (less than a millimetre); and its worst corners, where the next search starts.
        let mut pass = |k: usize, from: &[Worst]| -> Result<(Option<(Setting, CycleLoad)>, Vec<Worst>), ConfigError> {
            let (fails, least, worst) = at_worst(&accepted[k].0, Some(&excused), from)?;
            let failing = judged_on(&fails);
            if failing.is_empty() {
                return Ok((Some(accepted[k].clone()), worst));
            }
            if failing == ["collision"] && clearance - least < 1e-3 {
                let higher = raised_by(&accepted[k].0, clearance - least + 1e-6);
                if higher != accepted[k].0
                    && let Some((load, _)) = judged(&higher).filter(|(_, failed)| failed.is_empty())
                    && judged_on(&at_worst(&higher, Some(&excused), &worst)?.0).is_empty()
                {
                    return Ok((Some((higher, load)), worst));
                }
            }
            Ok((None, worst))
        };
        // The accepted steps from the fastest down, the first that passes what it is judged on taken (`fastest_passing`);
        // step 0 (the cycle as configured) passes by definition. Each search starts from the worst corners of the one
        // before. The fastest is not judged again where the nominal search already failed it on a check not excused.
        let (lo, result) = if nominal_fails.is_empty() {
            (last, (best.clone(), best_load.clone()))
        } else {
            let top =
                if matches!(judged_on(&nominal_fails)[..], [] | ["collision"]) { last } else { last.saturating_sub(1) };
            let found = fastest_passing(top, |k| {
                let (passed, worst) = pass(k, &from)?;
                from = worst;
                Ok(passed)
            })?;
            found.unwrap_or_else(|| (0, accepted[0].clone()))
        };
        let (nominal_duration, steps_back) = (best_load.duration, last - lo);
        (best, best_load) = result;
        robust = Some(Robust { nominal_duration, nominal_fails, excused, steps_back, runs: corner_runs, worst: true });
    } else if options.robust {
        let mut band_runs = 0;
        // The checks a setting fails in the bands, each once, and the least clearance to the obstacles there.
        let mut fails = |setting: &Setting| -> Result<(Vec<&'static str>, f64), ConfigError> {
            let changed = build(setting)?;
            let bounded = bounds(&changed)?;
            band_runs += 2 * bounded.len() + 1;
            let bands = verdict_bands(entry, &changed, &bounded)?;
            let least = bands.iter().find(|b| b.verdict.check == "collision").map_or(f64::INFINITY, |b| b.low);
            let mut out: Vec<&'static str> = bands.into_iter().filter(|b| !b.ok).map(|b| b.verdict.check).collect();
            out.sort();
            out.dedup();
            Ok((out, least))
        };
        let last = accepted.len() - 1;
        let (nominal_fails, mut least) = fails(&best)?;
        let excused = match (nominal_fails.is_empty(), last) {
            (true, _) => Vec::new(),
            (false, 0) => nominal_fails.clone(),
            (false, _) => fails(&accepted[0].0)?.0,
        };
        let judged_on = |checks: &[&'static str]| -> Vec<&'static str> {
            checks.iter().copied().filter(|c| !excused.contains(c)).collect()
        };
        // Pass or fail in the bands need not follow the cycle time, so the steps are judged from the fastest down, and
        // no further than the first that passes; the cycle as configured passes what it is judged on by definition.
        let (mut k, mut failing) = (last, judged_on(&nominal_fails));
        let result = loop {
            if failing.is_empty() {
                break accepted[k].clone();
            }
            // A step whose lifts over the obstacles the bounds sway nearer than the clearance, by less than a millimetre:
            // those lifts higher by that and 1 um, judged as written and in the bands.
            if failing == ["collision"] && clearance - least < 1e-3 {
                let higher = raised_by(&accepted[k].0, clearance - least + 1e-6);
                if higher != accepted[k].0
                    && let Some((load, _)) = judged(&higher).filter(|(_, failed)| failed.is_empty())
                    && judged_on(&fails(&higher)?.0).is_empty()
                {
                    break (higher, load);
                }
            }
            if k <= 1 {
                k = 0;
                break accepted[0].clone();
            }
            k -= 1;
            let (checks, at_k) = fails(&accepted[k].0)?;
            (failing, least) = (judged_on(&checks), at_k);
        };
        let (nominal_duration, steps_back) = (best_load.duration, last - k);
        (best, best_load) = result;
        robust = Some(Robust { nominal_duration, nominal_fails, excused, steps_back, runs: band_runs, worst: false });
    }
    let mut front = Vec::new();
    if options.pareto {
        let [v, a, j] = best.factors;
        let slower: Vec<Setting> = [0.8, 0.6, 0.4]
            .into_iter()
            .flat_map(|f| [[v, a * f, j * f], [v * f, a * f, j * f]])
            .map(|factors| Setting { factors, ..best.clone() })
            .collect();
        // Side by side, counted in their order.
        for result in on_all_cores(slower.len(), |i| evaluate(&slower[i])) {
            count(result);
        }
        front = non_dominated(&passed.borrow());
    }
    let (from, to) = (build(&start)?, build(&best)?);
    let mut changes: Vec<(String, String, String)> = to
        .leaves()
        .into_iter()
        .zip(from.leaves())
        .filter(|((_, after), (_, before))| after != before)
        .map(|((path, after), (_, before))| (path, before.to_string(), after.to_string()))
        .collect();
    let (old_cycle, new_cycle) =
        (as_configured.as_ref().unwrap_or(from.get("cycle.segment")?), to.get("cycle.segment")?);
    if old_cycle != new_cycle {
        changes.push(("cycle.segment".into(), old_cycle.to_string(), new_cycle.to_string()));
    }
    let lifts = lifts
        .iter()
        .enumerate()
        .filter(|(k, lift)| best.heights[*k] != lift.height || best.vias[*k].is_some())
        .map(|(k, lift)| LiftChange {
            segments: lift.segments,
            before: lift.height,
            after: best.heights[k],
            via: best.vias[k].clone().filter(|_| best.corners[k].is_none()),
            corners: best.corners[k],
        })
        .collect();
    Ok(Optimised { before, after: best_load, changes, lifts, routes, runs: runs.get(), robust, front })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Steps 1 to 5 where 5, 4 and 2 fail and 3 and 1 pass: the fastest that passes is 3, after judging 5, 4 and 3 (a
    /// bisection from 0 and 5 would judge 2, fail, and end at step 1). None pass: `None`, all five judged.
    #[test]
    fn the_fastest_passing_step_is_found_where_pass_and_fail_do_not_follow_the_steps() {
        let mut judged = Vec::new();
        let passes = [true, true, false, true, false, false];
        let found = fastest_passing(5, |k| -> Result<_, ()> {
            judged.push(k);
            Ok(passes[k].then_some(k * 10))
        });
        assert_eq!((found, judged), (Ok(Some((3, 30))), vec![5, 4, 3]));
        let mut count = 0;
        assert_eq!(fastest_passing(5, |_| -> Result<Option<()>, ()> { Ok((count += 1, None).1) }), Ok(None));
        assert_eq!(count, 5);
    }

    /// The line module's loss in the supply energy: efficiency eta = 0.9, the drive drew 100 J out of the DC link and fed
    /// 40 J into it, the bleeder took 2 J, so the module put 102 J in and took the 40 J out (mains 36 J arrive, through the
    /// module 142 J). The line gives 102 / 0.9 = 113.33 J and gets 36 J back, 77.33 J from the supply: the DC side's net
    /// 60 J, the bleeder's 2 J and the loss (1 / 0.9 - 1) 102 + (1 - 0.9) 40 = 15.33 J. Without the DC link simulated the
    /// net 60 J alone. The drives' electronics on top, over a cycle of 2 s: one prints 50 W, the other is estimated by 25 W and
    /// 10 W/A at 3 A, 55 W: 105 W * 2 s = 210 J. And by itself the module: 1000 J drawn from the line and 800 J taken out of the
    /// link to feed back at 0.98 lose 20 + 16 = 36 J (980 J arrive in the link, 784 J in the mains), not 0.02 of the 200 J left.
    #[test]
    fn the_supply_energy_has_the_line_modules_loss() {
        let cfg = Config::parse(
            "format_version = 1
[effects]
dc_link = true
regenerative_supply = true
[ratings]
line_module_efficiency = 0.9
",
        )
        .unwrap();
        let motor = MotorLoad {
            energy_in: 100.0,
            energy_regenerated: 40.0,
            mains_energy: 36.0,
            line_module_energy: 142.0,
            discharge_energy: 2.0,
            ..MotorLoad::default()
        };
        let load = CycleLoad { motors: vec![motor], ..CycleLoad::default() };
        assert!((link_energy(&cfg, &load) - (102.0 / 0.9 - 36.0)).abs() < 1e-9, "{}", link_energy(&cfg, &load));
        let off = Config::parse("format_version = 1\n[effects]\ndc_link = false\n").unwrap();
        assert!((link_energy(&off, &load) - 60.0).abs() < 1e-12);
        let drives = "format_version = 1\n[effects]\ndc_link = false\n[ratings]\ndrive_power_loss_w = 0.0\nmax_mean_power_w = 130.0\n\
                      [ratings.a]\ndrive_power_loss_w = 50.0\n[cabinet]\ndrive_loss_idle_w = 25.0\ndrive_loss_w_per_a = 10.0\n";
        let drives = Config::parse(drives).unwrap();
        let motor = |id: &str| MotorLoad { id: id.into(), energy_in: 30.0, rms_current: 3.0, ..MotorLoad::default() };
        let two = CycleLoad { motors: vec![motor("a"), motor("b")], duration: 2.0, ..CycleLoad::default() };
        assert!((supply_energy(&drives, &two) - (60.0 + 210.0)).abs() < 1e-9, "{}", supply_energy(&drives, &two));
        let shares = cfg.to_text().unwrap().replace("0.9", "0.98");
        let motor = MotorLoad { mains_energy: 784.0, line_module_energy: 980.0 + 800.0, ..MotorLoad::default() };
        let load = CycleLoad { motors: vec![motor], ..CycleLoad::default() };
        assert!((line_loss(&Config::parse(&shares).unwrap(), &load) - 36.0).abs() < 1e-9);
    }

    /// A lift whose corners are rounded keeps to `lowest` where the tolerance is 3 / 16 of its height above it: from
    /// pick and place at 0 up to 0.3 m and across 0.4 m, `lowest` 0.25 m, the corners rounded within 3 * 0.05 / 16 =
    /// 9.375 mm start d = 16 / 3 of that = 0.05 m before each corner (`path::round_corners`, a right angle), at 0.25 m on
    /// the way up and down: the path stays at `lowest` or above. Half as much again starts 0.075 m before the corners, at
    /// 0.225 m, below `lowest`: refused. At 0.3 m/s, which the curve allows (its tightest radius sqrt(2) d / 3 = 23.6 mm at
    /// 200 m/s^3: (200 * 0.0236^2)^(1/3) = 0.48 m/s), so that rounding by all of d is the quickest; at 1 m/s a stop is.
    #[test]
    fn a_lift_with_rounded_corners_keeps_above_the_lowest_height() {
        let axis = |id| sim_core::AxisInfo {
            id,
            key: "",
            unit: "m",
            min: -1.0,
            max: 1.0,
            max_vel: 0.3,
            max_acc: 10.0,
            max_jerk: 200.0,
        };
        let axes = [axis("x"), axis("z")];
        let lift = Lift {
            segments: [0, 1, 2],
            from: vec![0.0, 0.0],
            to: vec![0.4, 0.0],
            height: 0.3,
            up: 1.0,
            lowest: 0.25,
            needed: 0.25,
            over: None,
            profile: None,
            payload: true,
        };
        let path = |corner: f64| lift_path(&axes, 1e-3, 0.0, &lift, (0.3, Some(corner)), &[]);
        let lowest = |points: &[(f64, Vec<f64>)]| {
            points.iter().filter(|(_, p)| p[0] > 1e-9 && p[0] < 0.4 - 1e-9).map(|(_, p)| p[1]).fold(1.0, f64::min)
        };
        let rounded = path(3.0 * 0.05 / 16.0).expect("keeps to lowest");
        assert!((lowest(&rounded) - 0.25).abs() < 1e-3, "{}", lowest(&rounded));
        assert!(path(1.5 * 3.0 * 0.05 / 16.0).is_none());
    }

    /// The front keeps what no other point beats in all three figures at once. By hand, as (cycle time, energy,
    /// utilisation): A (1, 3, 0.5) and B (2, 2, 0.5) beat each other in one figure each, so both stay; C (2, 3, 0.5) is
    /// beaten by both; D (3, 1, 0.9) is the slowest but takes the least energy, so it stays; E is A again and is kept
    /// once; F (1, 3, 0.6) is A with a higher utilisation, beaten by A alone.
    #[test]
    fn the_front_keeps_the_points_no_other_beats_in_every_figure() {
        let point = |duration: f64, energy: f64, utilisation: f64| FrontPoint {
            duration,
            energy,
            utilisation,
            factors: [1.0; 3],
            blending: false,
            shaping: false,
        };
        let (a, b, c, d, f) = (
            point(1.0, 3.0, 0.5),
            point(2.0, 2.0, 0.5),
            point(2.0, 3.0, 0.5),
            point(3.0, 1.0, 0.9),
            point(1.0, 3.0, 0.6),
        );
        let front = non_dominated(&[d.clone(), c, b.clone(), a.clone(), a.clone(), f]);
        assert_eq!(front, [a, b, d]);
    }
}
