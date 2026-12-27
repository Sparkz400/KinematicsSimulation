//! Where the tool's error comes from: a bar per cause, at the cycle's worst stop and at the worst moment of its moves.
//!
//! The error e(t) = planned tool - tool of one repeated pass is a vector over the machine's axes in m; where axes turn too,
//! the way of the tool's point in space; of a single turning axis in rad. At each of the two moments it is taken along its own direction n, so that the bars add up with their signs:
//!
//! ```text
//! |e| = following + sum of the causes + rest
//! ```
//!
//! - A cause with a switch: e . n less that of the same pass with its effects off. One without a switch, a stiffness k: twice
//!   what doubling k takes away, since a deflection goes with 1 / k.
//! - `following`: what the motors lag behind the plan in a pass with every other cause off.
//! - Heat and pitch move the axis against its encoder without touching the dynamics (`accuracy::AxisErrors`): exact.
//! - `rest`: what the causes do to each other, and what has no bar. It is shown, not shared out.
//!
//! What differs from pass to pass, or swings about the mean at a stop, has no sign and is added in squares (`random`). The
//! swing is that of a pass without the encoder's steps and the noise, whose bars have their part of it already.
//!
//! A second way to each bar where there is one, from the parts' data without the run: half the play times what the tool moves
//! per turn of the motor; half a count's spread the same way; and for the compliances the deflection under weight
//! (`Machine::equilibrium`) and inertia, the latter from the linear model: how much further than its motors the tool swings at
//! low frequency, per acceleration; for a screw the force on its nut times the compliance of shaft, nut and bearing where the
//! nut stands. That leaves out friction and process forces, and says so.
//!
//! With `[tolerances]` in the config a bar of its own beside them, in neither sum: what manufacture and assembly make of the
//! error there (`tolerances`).
//!
//! Beside each bar its lever: a run with the value behind it changed by a stated factor.

use crate::analysis::on_all_cores;
use crate::learn::{Pass, Runner, Ways, length};
use crate::linear::{Friction, in_motion, linearise, solve, switches};
use crate::shapes::C;
use crate::transmission::{BallScrew, shaft_ea};
use sim_core::{Config, ConfigError, Machine, MachineEntry};
use std::f64::consts::TAU;

/// How a cause is taken out of a run.
enum Without {
    /// Effects off, those of the config that have one of these names.
    Off(&'static [&'static str]),
    /// Values doubled: every config key that starts and ends so.
    Stiffer(&'static [(&'static str, &'static str)]),
    /// Values so many times as large that the cause is gone.
    Times(&'static [(&'static str, &'static str)], f64),
}

struct Cause {
    key: &'static str,
    without: Without,
    /// Config keys that start and end so, changed together by `factor`: what one could buy.
    lever: &'static [(&'static str, &'static str)],
    factor: f64,
    /// Without a sign from pass to pass.
    random: bool,
}

const CAUSES: [Cause; 10] = [
    Cause {
        key: "error-backlash",
        without: Without::Off(&["gearbox_backlash", "gearbox_lost_motion", "amplifier_backlash"]),
        lever: &[("gearbox", "backlash_rad"), ("gearbox", "lost_motion_band_rad"), ("plate", "backlash_rad")],
        factor: 0.5,
        random: false,
    },
    Cause {
        key: "error-gearbox-twist",
        without: Without::Stiffer(GEARBOX),
        lever: GEARBOX,
        factor: 1.5,
        random: false,
    },
    Cause {
        key: "error-belt",
        without: Without::Off(&["belt_stretch", "band_elasticity", "web_stretch"]),
        lever: &[
            ("belt", "stiffness_ea_n"),
            ("elbow_band", "span_stiffness_n_m"),
            ("wrist_band", "span_stiffness_n_m"),
        ],
        factor: 1.5,
        random: false,
    },
    Cause { key: "error-screw", without: Without::Stiffer(SCREW), lever: SCREW, factor: 1.5, random: false },
    Cause {
        key: "error-bending",
        without: Without::Off(&[
            "beam_sag",
            "beam_vertical_mode",
            "z_axis_bending",
            "link_bending",
            "link_elasticity",
            "arm_bending",
            "bar_elasticity",
            "tool_flex",
            "shaft_torsion",
            "amplifier_compliance",
            "gantry_yaw",
        ]),
        lever: &[
            ("beam", "bending_stiffness_nm2"),
            ("tool_flex", "_n_m"),
            ("tool_flex", "_nm_rad"),
            ("tool_flex", "_nm2"),
            ("upper_arm", "stiffness_nm_rad"),
            ("upper_arm", "stiffness_n_m"),
            ("upper_arm", "youngs_modulus_pa"),
            ("rod", "youngs_modulus_pa"),
            ("link_bending", "youngs_modulus_pa"),
            ("plate", "stiffness_nm_rad"),
            ("shaft", "stiffness_nm_rad"),
        ],
        factor: 1.5,
        random: false,
    },
    Cause {
        key: "error-stand",
        without: Without::Off(&["frame_compliance", "base_compliance"]),
        lever: &[("frame", "stiffness_n_m"), ("base.stiffness", "_n_m"), ("base.tilt_stiffness", "_nm_rad")],
        factor: 1.5,
        random: false,
    },
    Cause {
        key: "error-friction",
        without: Without::Off(&[
            "guide_friction",
            "joint_friction",
            "motor_friction",
            "motor_stiction",
            "gearbox_mesh_friction",
            "gearbox_drag",
            "cylinder_friction",
            "telescope_friction",
            "winch_friction",
            "dancer_friction",
            "slide_presliding",
            "film_friction",
        ]),
        lever: &[("", "coulomb_n"), ("", "coulomb_nm")],
        factor: 0.5,
        random: false,
    },
    Cause {
        key: "error-ripple",
        without: Without::Off(&["torque_ripple", "detent_torque", "tooth_meshing"]),
        lever: &[("motor", "cogging_nm"), ("motor", "ripple_fraction")],
        factor: 0.5,
        random: false,
    },
    Cause {
        key: "error-encoder",
        // The speed still the difference per cycle: with the switch the loop would lose its delay as well.
        without: Without::Times(COUNTS, 1000.0),
        lever: COUNTS,
        factor: 2.0,
        random: true,
    },
    Cause { key: "error-noise", without: Without::Off(&["sensor_noise"]), lever: &[], factor: 1.0, random: true },
];
const GEARBOX: &[(&str, &str)] = &[("gearbox", "stiffness_nm_rad"), ("gearbox", "k2_nm_rad"), ("gearbox", "k3_nm_rad")];
/// The three springs in series; `budget` writes the shaft's into a config that has it by its diameter.
const SCREW: &[(&str, &str)] =
    &[("screw", "bearing_stiffness_n_m"), ("screw", "nut_stiffness_n_m"), ("screw", "stiffness_ea_n")];
const COUNTS: &[(&str, &str)] = &[("drive", "encoder_counts_per_rev")];
/// Tables that act only with one of these effects.
const ONLY_WITH: [(&str, &[&str]); 7] = [
    ("base.", &["base_compliance"]),
    ("frame.", &["frame_compliance"]),
    ("tool_flex.z_axis", &["z_axis_bending"]),
    ("tool_flex.", &["tool_flex", "z_axis_bending"]),
    ("beam.", &["beam_sag", "beam_vertical_mode"]),
    ("upper_arm.", &["link_elasticity", "arm_bending"]),
    ("link_bending.", &["link_bending"]),
];
/// `following`'s lever: the position gain.
const GAIN: (&[(&str, &str)], f64) = (&[("drive", "kv_1_s")], 1.3);

/// What changing a value brings.
#[derive(Debug, Clone, PartialEq)]
pub struct Lever {
    /// The config keys changed, or the effect switched on.
    pub paths: Vec<String>,
    /// By how much they are multiplied; NaN for an effect switched on.
    pub factor: f64,
    /// What the whole error, along its direction, changes by, in the unit of the budget.
    pub change: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Bar {
    /// Its key: `error-belt`.
    pub cause: &'static str,
    /// Along the error's direction, with its sign; of a random cause its rms.
    pub value: f64,
    /// The second way.
    pub calculated: Option<f64>,
    pub lever: Option<Lever>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Moment {
    /// `error-at-rest` or `error-in-motion`.
    pub key: &'static str,
    /// From the pass's start, s.
    pub time: f64,
    /// The tool's setpoint there.
    pub pose: Vec<f64>,
    /// The error's length there: at a stop of its mean over the second half of the dwell.
    pub total: f64,
    /// Of the error, 1 long: over the axes, or x, y and z in space where axes turn beside others.
    pub direction: Vec<f64>,
    /// The largest first.
    pub bars: Vec<Bar>,
    /// `total` less the bars.
    pub rest: f64,
    pub random: Vec<Bar>,
    /// What the config's `[tolerances]` make of it, one standard deviation over the machines built to them; `None` without
    /// them. It is the same in every pass, and the run, whose machine is exactly its drawing, has nothing of it.
    pub geometry: Option<Bar>,
}

impl Moment {
    /// The random causes together: the root of the sum of their squares.
    pub fn scatter(&self) -> f64 {
        self.random.iter().map(|b| b.value * b.value).sum::<f64>().sqrt()
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Budget {
    /// In rad, not m.
    pub angle: bool,
    pub moments: Vec<Moment>,
}

impl Budget {
    /// The unit figures are shown in, and how many of it one m or rad is.
    pub fn unit(&self) -> (&'static str, f64) {
        (if self.angle { "µrad" } else { "µm" }, 1e6)
    }

    /// What a lever is and brings, in words: "belt.stiffness_ea_n × 1.5: -12.3 µm".
    pub fn lever_text(&self, lever: &Lever, tr: &sim_core::Translations) -> String {
        let (unit, per) = self.unit();
        let more = if lever.paths.len() > 1 { ", …" } else { "" };
        let what = match lever.factor.is_nan() {
            true => format!("{} {}", lever.paths[0], tr.tr("error-lever-on")),
            false => format!("{}{more} × {}", lever.paths[0], lever.factor),
        };
        format!("{what}: {:+.2} {unit}", per * lever.change)
    }
}

/// The config's keys of numbers that start and end so, those that are 0 or act on nothing left out.
fn keys(cfg: &Config, parts: &[(&str, &str)]) -> Vec<String> {
    let own = |k: &String| !["bounds.", "ratings.", "effects.", "temperature."].iter().any(|t| k.starts_with(t));
    let named = |k: &String| parts.iter().any(|(start, end)| k.starts_with(start) && k.ends_with(end));
    let there = |k: &String| cfg.f64(k).is_ok_and(|x| x != 0.0);
    let acts = |k: &String| {
        let on = |e: &&str| cfg.bool(&format!("effects.{e}")).unwrap_or(false);
        ONLY_WITH.iter().filter(|(table, _)| k.starts_with(table)).all(|(_, effects)| effects.iter().any(on))
    };
    cfg.number_keys().into_iter().filter(|k| own(k) && named(k) && there(k) && acts(k)).collect()
}

fn scaled(cfg: &Config, paths: &[String], factor: f64) -> Result<Config, ConfigError> {
    let mut out = cfg.clone();
    for path in paths {
        let value = factor * cfg.f64(path)?;
        let whole = matches!(cfg.get(path)?, toml::Value::Integer(_));
        out.set(path, if whole { (value.round() as i64).into() } else { value.into() })?;
    }
    Ok(out)
}

/// `cfg` without the cause; `None` where it has none of it.
fn without(cfg: &Config, cause: &Cause) -> Result<Option<Config>, ConfigError> {
    match &cause.without {
        Without::Off(names) => {
            let mut out = cfg.clone();
            let on = |n: &String| names.contains(&n.as_str()) && cfg.bool(&format!("effects.{n}")).unwrap_or(false);
            let found: Vec<String> = switches(cfg)?.into_iter().filter(on).collect();
            for name in &found {
                out.set(&format!("effects.{name}"), false.into())?;
            }
            Ok((!found.is_empty()).then_some(out))
        }
        Without::Stiffer(parts) => {
            let paths = keys(cfg, parts);
            if paths.is_empty() { Ok(None) } else { scaled(cfg, &paths, 2.0).map(Some) }
        }
        Without::Times(parts, factor) => {
            let paths = keys(cfg, parts);
            let on = cfg.bool("effects.encoder_resolution").unwrap_or(false);
            if paths.is_empty() || !on { Ok(None) } else { scaled(cfg, &paths, *factor).map(Some) }
        }
    }
}

/// `cfg` with the axial stiffness of every screw's shaft written out, as its root diameter gives it.
fn with_shafts(cfg: &Config) -> Result<Config, ConfigError> {
    let mut out = cfg.clone();
    for table in screws(cfg) {
        let path = format!("{table}.stiffness_ea_n");
        if cfg.get(&path).is_err() {
            let ea = shaft_ea(cfg.f64(&format!("{table}.root_diameter_m"))?);
            out.set_within(&path, ea.into(), cfg, &[&path])?;
        }
    }
    Ok(out)
}

/// The config's tables of a ball screw: `screw`, `screw_z`.
fn screws(cfg: &Config) -> Vec<String> {
    let keys = cfg.number_keys().into_iter();
    keys.filter_map(|k| k.strip_suffix(".bearing_stiffness_n_m").filter(|t| t.starts_with("screw")).map(String::from))
        .collect()
}

/// By how much each motor would have to turn further for its nut to stand where a stiff screw has it, rad, with the motors
/// at `angle` and accelerated by `acc`: the force on the nut (the rigid model's torque without the rotor, the gearbox and the
/// screw themselves) over the stiffness of shaft, nut and bearing there. 0 for a motor without a screw; `None` where two
/// tables of the config may be its screw's.
fn screw_turns(machine: &dyn Machine, cfg: &Config, angle: &[f64], acc: &[f64]) -> Option<Vec<f64>> {
    let tables = screws(cfg).into_iter().map(|table| -> Option<BallScrew> {
        let mut all: toml::Table = cfg.to_text().ok()?.parse().ok()?;
        all.insert("screw".into(), cfg.get(&table).ok()?.clone());
        BallScrew::from_config(&Config::parse(&toml::to_string(&all).ok()?).ok()?).ok()
    });
    let tables = tables.collect::<Option<Vec<BallScrew>>>()?;
    let checks = machine.rating_checks();
    let mut torque = vec![0.0; angle.len()];
    machine.rigid_motor_torque(angle, &vec![0.0; angle.len()], acc, &mut torque);
    let of = |k: usize| -> Option<f64> {
        let limit = |name: &str| checks.iter().find(|c| c.check == name && c.motor == Some(k)).map(|c| c.limit);
        let (Some(speed), Some(force)) = (limit("screw-speed"), limit("screw-static")) else { return Some(0.0) };
        // The machine names no table: the one that gives the motor's limits is its screw's.
        let mut fits = tables.iter().filter(|s| s.allowed_speed_rpm() == speed && s.allowed_static_force() == force);
        let screw = fits.next().filter(|_| fits.next().is_none())?;
        let own = crate::catalog::motor_config(cfg, machine.motors()[k].id).ok()?;
        let (gear, input) = (own.f64("gearbox.ratio").unwrap_or(1.0), own.f64("gearbox.inertia_at_input_kgm2"));
        let itself = own.f64("motor.rotor_inertia_kgm2").ok()? + input.unwrap_or(0.0) + screw.inertia() / (gear * gear);
        let per_metre = gear * screw.ratio();
        let from_bearing = screw.fixed_bearing_at.map(|at| (angle[k] / per_metre - at).abs());
        let stiffness = screw.stiffness(from_bearing.unwrap_or(screw.softest_position()));
        Some((torque[k] - itself * acc[k]) * per_metre * per_metre / stiffness)
    };
    (0..angle.len()).map(of).collect()
}

/// One repeated pass of `cfg`, its errors at the tool and at the motors, per profile cycle.
fn run(entry: &MachineEntry, cfg: &Config) -> Result<(Pass, f64), ConfigError> {
    let mut runner = Runner::new(entry, cfg)?;
    let pass = runner.pass(None)?;
    Ok((pass, runner.sim.control.profile_steps() as f64 * runner.sim.dt))
}

/// The samples the budget is made of: a window, whose mean is the error, and its worst sample.
struct Window {
    key: &'static str,
    from: usize,
    to: usize,
}

impl Window {
    fn mean(&self, errors: &[Vec<f64>]) -> Vec<f64> {
        let rows = &errors[self.from.min(errors.len())..self.to.min(errors.len())];
        let mut out = vec![0.0; errors.first().map_or(0, Vec::len)];
        rows.iter().for_each(|r| out.iter_mut().zip(r).for_each(|(o, x)| *o += x / rows.len() as f64));
        out
    }

    /// The rms of `errors` less `other`, along `n`, about its mean.
    fn spread(&self, errors: &[Vec<f64>], other: Option<&[Vec<f64>]>, n: &[f64]) -> f64 {
        let at = |k: usize| along(&errors[k], n) - other.and_then(|o| o.get(k)).map_or(0.0, |o| along(o, n));
        let count = (self.to - self.from) as f64;
        let mean = (self.from..self.to).map(at).sum::<f64>() / count;
        ((self.from..self.to).map(|k| (at(k) - mean).powi(2)).sum::<f64>() / count).sqrt()
    }
}

fn along(e: &[f64], n: &[f64]) -> f64 {
    e.iter().zip(n).map(|(a, b)| a * b).sum()
}

/// The worst stop, the second half of a dwell, and the worst moment of a move.
fn windows(set: &[Vec<f64>], errors: &[Vec<f64>]) -> Vec<Window> {
    let still = |k: usize| k > 0 && set[k].iter().zip(&set[k - 1]).all(|(a, b)| (a - b).abs() < 1e-12);
    let size = length;
    let (mut stops, mut from) = (Vec::new(), None);
    for k in 0..=set.len() {
        match (k < set.len() && still(k), from) {
            (true, None) => from = Some(k),
            (false, Some(start)) => {
                // Two samples at least to be a stop and not a turning point.
                if k - start >= 4 {
                    stops.push(Window { key: "error-at-rest", from: (start + k) / 2, to: k });
                }
                from = None;
            }
            _ => {}
        }
    }
    let rest = stops.into_iter().max_by(|a, b| size(&a.mean(errors)).total_cmp(&size(&b.mean(errors))));
    let moving = (0..set.len()).filter(|&k| !still(k)).max_by(|&a, &b| size(&errors[a]).total_cmp(&size(&errors[b])));
    rest.into_iter().chain(moving.map(|k| Window { key: "error-in-motion", from: k, to: k + 1 })).collect()
}

/// How far the parts behind the motors give at `pose` with the motors accelerated by `acc`: the tool less where its motors
/// would put it, under weight and inertia.
pub(crate) fn deflection(entry: &MachineEntry, cfg: &Config, pose: &[f64], acc: &[f64]) -> Option<Vec<f64>> {
    // The play closed, as the linear model has it: without load the rotor would stand anywhere in it.
    let machine = (entry.build)(&in_motion(cfg).ok()?).ok()?;
    let (axes, motors) = (pose.len(), acc.len());
    let (mut state, mut torque) = (Vec::new(), vec![0.0; motors]);
    machine.equilibrium(pose, &mut state, &mut torque);
    let (mut angle, mut speed) = (vec![0.0; motors], vec![0.0; motors]);
    machine.motor_state(&state, &mut angle, &mut speed);
    let (mut tool, mut rate) = (vec![0.0; axes], vec![0.0; axes]);
    machine.tool_state(&state, &mut tool, &mut rate);
    let mut rigid = tool.clone();
    machine.forward(&angle, &mut rigid);
    let mut out: Vec<f64> = tool.iter().zip(&rigid).map(|(a, b)| a - b).collect();
    if acc.iter().any(|a| *a != 0.0) {
        // T, the tool per motor angle, falls with the square of the frequency from the kinematics' J: x = J q - D q''.
        let model = linearise(entry, cfg, Some(pose), Friction::None).ok()?;
        let ratio = |hz: f64| -> Option<Vec<Vec<C>>> {
            let at = |output: usize, input: usize| model.response(output, input, hz);
            // T G = H is G^T T^T = H^T, a row per input.
            let rows =
                (0..motors).map(|i| (0..motors).chain(2 * motors..2 * motors + axes).map(|o| at(o, i)).collect());
            solve(rows.collect::<Option<Vec<Vec<C>>>>()?)
        };
        let (low, high) = (ratio(1.0)?, ratio(3.0)?);
        for (axis, o) in out.iter_mut().enumerate() {
            for (k, a) in acc.iter().enumerate() {
                *o -= (high[k][axis][0] - low[k][axis][0]) / (TAU * TAU * (9.0 - 1.0)) * a;
            }
        }
    }
    out.iter().all(|x| x.is_finite()).then_some(out)
}

/// The budget of `cfg`'s cycle, or its path.
pub fn budget(entry: &MachineEntry, cfg: &Config) -> Result<Budget, ConfigError> {
    let cfg = &with_shafts(&crate::catalog::resolve(entry, cfg)?)?;
    let causes: Vec<(&Cause, Config)> =
        CAUSES.iter().filter_map(|c| Some(without(cfg, c).transpose()?.map(|w| (c, w)))).collect::<Result<_, _>>()?;
    // Every cause gone that has a switch: what is left at the motors is the loops' own lag.
    let mut ideal = cfg.clone();
    for (cause, off) in &causes {
        if let Without::Off(names) = cause.without {
            for n in names.iter().filter(|n| off.bool(&format!("effects.{n}")).is_ok()) {
                ideal.set(&format!("effects.{n}"), false.into())?;
            }
        }
    }
    let mut levers: Vec<(&'static str, Vec<String>, f64, Config)> = Vec::new();
    let bought = causes.iter().map(|(c, _)| (c.key, c.lever, c.factor)).chain([("error-following", GAIN.0, GAIN.1)]);
    for (key, parts, factor) in bought {
        let paths = keys(cfg, parts);
        if !paths.is_empty() {
            let changed = scaled(cfg, &paths, factor)?;
            levers.push((key, paths, factor, changed));
        }
    }
    // Without what differs from pass to pass, whose swing is the machine's own.
    let mut quiet = cfg.clone();
    for cause in CAUSES.iter().filter(|c| c.random) {
        quiet = without(&quiet, cause)?.unwrap_or(quiet);
    }
    let plans: Vec<&Config> = [cfg, &ideal, &quiet]
        .into_iter()
        .chain(causes.iter().map(|c| &c.1))
        .chain(levers.iter().map(|l| &l.3))
        .collect();
    // A run the machine cannot make without the cause, or with the lever, gives no bar.
    let mut runs = on_all_cores(plans.len(), |i| run(entry, plans[i])).into_iter();
    let ((full, cycle), ideal_run) = (runs.next().expect("the first plan")?, runs.next().and_then(Result::ok));
    let n = full.set.len();
    let quiet_run = runs.next().and_then(Result::ok).filter(|(p, _)| p.set.len() == n);
    let mut others: Vec<Option<Pass>> =
        runs.map(|r| r.ok().map(|(pass, _)| pass).filter(|p| p.set.len() == n)).collect();
    let changed = others.split_off(causes.len());

    let sim = crate::Sim::new(entry, cfg)?;
    let machine = &sim.machine;
    // From here on every error is the way of the tool, not that of the axes.
    let ways = Ways::new(&**machine, &full.set[0]);
    let as_ways = |mut pass: Pass| {
        for errors in &mut pass.errors {
            errors.iter_mut().zip(&full.set).for_each(|(e, set)| *e = ways.of(set, e));
        }
        pass
    };
    let others: Vec<Option<Pass>> = others.into_iter().map(|p| p.map(as_ways)).collect();
    let changed: Vec<Option<Pass>> = changed.into_iter().map(|p| p.map(as_ways)).collect();
    let ideal_run = ideal_run.filter(|(p, _)| p.set.len() == n).map(|(p, _)| as_ways(p));
    let quiet_run = quiet_run.map(|(p, _)| as_ways(p));
    let errors: Vec<Vec<f64>> = full.errors[2].iter().zip(&full.set).map(|(e, set)| ways.of(set, e)).collect();
    // What heat and pitch move the axes by, at every sample; the error is the plan less the tool, so with a minus.
    let mapped = |cfg: &Config| -> Result<Vec<Vec<f64>>, ConfigError> {
        let errors = crate::accuracy::axis_errors(cfg, &sim)?;
        let at = |set: &Vec<f64>| {
            let mut out = vec![0.0; set.len()];
            for e in &errors {
                out[e.axis] -= e.offset(set[e.axis], e.part.map_or(0.0, |p| sim.heated[p].rise));
            }
            ways.of(set, &out)
        };
        Ok(full.set.iter().map(at).collect())
    };
    let mut maps = Vec::new();
    for (key, name, other) in
        [("error-heat", "thermal_growth", "lead_error"), ("error-pitch", "lead_error", "thermal_growth")]
    {
        if cfg.bool(&format!("effects.{name}")).unwrap_or(false) {
            let mut alone = cfg.clone();
            if cfg.get(&format!("effects.{other}")).is_ok() {
                alone.set(&format!("effects.{other}"), false.into())?;
            }
            maps.push((key, mapped(&alone)?));
        }
    }
    let mut tool = errors.clone();
    for (_, map) in &maps {
        tool.iter_mut().zip(map).for_each(|(t, m)| t.iter_mut().zip(m).for_each(|(t, m)| *t += m));
    }

    let given = crate::tolerances::given(cfg);
    let geometry = given.then(|| crate::tolerances::Geometry::new(entry, cfg)).transpose()?;
    let motors = machine.motors().len();
    let moments = windows(&full.set, &tool).into_iter().map(|w| -> Result<Moment, ConfigError> {
        let mut direction = w.mean(&tool);
        let total = along(&direction, &direction).sqrt();
        direction.iter_mut().for_each(|d| *d = if total > 0.0 { *d / total } else { 0.0 });
        let dir = &direction;
        let of = |errors: &[Vec<f64>]| along(&w.mean(errors), dir);
        let whole = of(&errors);
        // The place, how the motors speed up there, and how the tool moves with each.
        let middle = (w.from + w.to) / 2;
        let at = |k: usize| {
            let mut out = vec![0.0; motors];
            machine.inverse(&full.set[k], &mut out);
            out
        };
        let (behind, here, ahead) = (at(middle.saturating_sub(1)), at(middle), at((middle + 1).min(n - 1)));
        let moving = w.key == "error-in-motion" && middle > 0 && middle + 1 < n;
        let acc: Vec<f64> = (0..motors)
            .map(|k| if moving { (ahead[k] - 2.0 * here[k] + behind[k]) / (cycle * cycle) } else { 0.0 })
            .collect();
        let per_turn: Vec<f64> = (0..motors)
            .map(|k| {
                let place = |by: f64| {
                    let (mut q, mut x) = (here.clone(), full.set[middle].clone());
                    q[k] += by;
                    machine.forward(&q, &mut x);
                    x.iter_mut().zip(&full.set[middle]).for_each(|(x, set)| *x -= set);
                    along(&ways.of(&full.set[middle], &x), dir)
                };
                (place(1e-4) - place(-1e-4)) / 2e-4
            })
            .collect();
        let pose = &full.set[middle];
        let given = deflection(entry, cfg, pose, &acc).map(|d| ways.of(pose, &d));
        let lever = |key: &str| {
            let i = levers.iter().position(|l| l.0 == key)?;
            let change = of(&changed[i].as_ref()?.errors[2]) - whole;
            // A value the machine does not read changes nothing, and nothing to the last digits only the rounding.
            (change.abs() > 1e-9 * total).then_some(())?;
            Some(Lever { paths: levers[i].1.clone(), factor: levers[i].2, change })
        };
        let (mut bars, mut random) = (Vec::new(), Vec::new());
        for ((cause, off), pass) in causes.iter().zip(&others) {
            let Some(pass) = pass else { continue };
            // A doubled stiffness takes away half of the deflection.
            let times = if matches!(cause.without, Without::Stiffer(_)) { 2.0 } else { 1.0 };
            let part = times * (whole - of(&pass.errors[2]));
            let of_motors = |value: &dyn Fn(&Config, usize) -> Option<f64>| -> Option<Vec<f64>> {
                (0..motors)
                    .map(|k| {
                        let own = crate::catalog::motor_config(cfg, machine.motors()[k].id).ok()?;
                        Some(value(&own, k)? * per_turn[k])
                    })
                    .collect()
            };
            let calculated = match cause.key {
                "error-backlash" => of_motors(&|own, _| {
                    let play = own.f64("gearbox.backlash_rad").ok()?;
                    // Only where the gearbox's play is in the run; its lost motion has no such formula.
                    let on = cfg.bool("effects.gearbox_backlash").unwrap_or(false)
                        && !cfg.bool("effects.gearbox_lost_motion").unwrap_or(false);
                    on.then(|| 0.5 * play * own.f64("gearbox.ratio").unwrap_or(1.0))
                })
                .map(|m| m.iter().map(|x| x.abs()).sum::<f64>().copysign(part)),
                "error-encoder" => of_motors(&|_, k| Some(sim.control.drive_params_of(k).encoder_step / 12f64.sqrt()))
                    .map(|m| m.iter().map(|x| x * x).sum::<f64>().sqrt()),
                "error-friction" | "error-ripple" => None,
                "error-screw" => screw_turns(&**machine, cfg, &here, &acc)
                    .and_then(|t| of_motors(&|_, k| Some(t[k])))
                    .map(|m| m.iter().sum()),
                _ => deflection(entry, off, pose, &acc)
                    .map(|d| ways.of(pose, &d))
                    .zip(given.as_ref())
                    .map(|(less, all)| -times * (along(all, dir) - along(&less, dir))),
            };
            let value = if cause.random {
                // Over the whole pass: a single moment has no spread.
                let all = Window { key: "", from: 0, to: n };
                all.spread(&errors, Some(&pass.errors[2]), dir)
            } else {
                part
            };
            let bar = Bar { cause: cause.key, value, calculated, lever: lever(cause.key) };
            if cause.random { random.push(bar) } else { bars.push(bar) }
        }
        if let Some(pass) = &ideal_run {
            let value = of(&pass.errors[0]);
            bars.push(Bar { cause: "error-following", value, calculated: None, lever: lever("error-following") });
        }
        for (key, map) in &maps {
            // A scale on the load sees both.
            let scale = cfg.get("effects.load_encoder").is_ok();
            let paths = vec!["effects.load_encoder".to_string()];
            let lever = scale.then(|| Lever { paths, factor: f64::NAN, change: -of(map) });
            bars.push(Bar { cause: key, value: of(map), calculated: Some(of(map)), lever });
        }
        if let ("error-at-rest", Some(quiet)) = (w.key, &quiet_run) {
            let value = w.spread(&quiet.errors[2], None, dir);
            random.push(Bar { cause: "error-swing", value, calculated: None, lever: None });
        }
        bars.sort_by(|a, b| b.value.abs().total_cmp(&a.value.abs()));
        let rest = total - bars.iter().map(|b| b.value).sum::<f64>();
        let geometry = geometry.as_ref().map(|g| g.spread(&**machine, pose, dir)).transpose()?;
        let geometry = geometry.map(|value| Bar { cause: "error-geometry", value, calculated: None, lever: None });
        Ok(Moment {
            geometry,
            key: w.key,
            time: middle as f64 * cycle,
            pose: pose.clone(),
            total,
            direction,
            bars,
            rest,
            random,
        })
    });
    Ok(Budget { angle: ways.angle, moments: moments.collect::<Result<_, _>>()? })
}
