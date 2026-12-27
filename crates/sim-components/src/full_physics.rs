//! What the effects that ship off do to a machine's cycle (`sim-cli full-physics`): every switch of `[effects]` that is
//! physics (`effects.toml`) and off is switched on, the cycle run and judged, and set against the config as it is. Which
//! could not be switched on and why, which rest on estimates, and what each does alone, ranked. And without a run which effects a
//! result leaves out and how large they are, where that can be told from the machine at rest and its data (`left_out`), for
//! every front end to say beside its checks.

use crate::Sim;
use crate::analysis::{CycleLoad, Verdict, analyse_cycle_with, on_all_cores, supply_energy, utilisation, verdicts};
use crate::error_budget::deflection;
use crate::finding::{Finding, Findings};
use crate::learn::{Ways, length};
use crate::strength::worse;
use sim_core::{Config, ConfigError, MachineEntry, Translations};
use std::sync::LazyLock;

static EFFECTS: LazyLock<toml::Table> = LazyLock::new(|| include_str!("effects.toml").parse().expect("effects.toml"));

/// What a switch is (`effects.toml`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Kind {
    Physics,
    Choice,
    NotInACycle,
}

/// `None`: a switch that neither list has.
pub fn kind(effect: &str) -> Option<Kind> {
    let listed = |key: &str| EFFECTS[key].as_array().is_some_and(|l| l.iter().any(|e| e.as_str() == Some(effect)));
    match () {
        () if EFFECTS["physics"].as_table().is_some_and(|t| t.contains_key(effect)) => Some(Kind::Physics),
        () if listed("choice") => Some(Kind::Choice),
        () if listed("not_in_a_cycle") => Some(Kind::NotInACycle),
        () => None,
    }
}

/// Every physical effect in the order it is switched on, with the starts of the keys it alone brings in.
fn physics() -> impl Iterator<Item = (&'static str, Vec<&'static str>)> {
    let lines = include_str!("effects.toml").lines().skip_while(|l| *l != "[physics]");
    lines.filter_map(|l| l.split_once(" = ")).map(|(name, _)| {
        let values = EFFECTS["physics"][name].as_array().expect("a list");
        (name, values.iter().filter_map(toml::Value::as_str).collect())
    })
}

/// Why an effect stays off.
#[derive(Debug, Clone, PartialEq)]
pub enum Off {
    /// It and this one cannot both be on.
    Excluded(&'static str),
    Refused(ConfigError),
}

/// `cfg` with every physical effect on that it has a switch for and that can be on: which were switched on, and which not.
#[derive(Debug, Clone)]
pub struct Full {
    pub config: Config,
    pub on: Vec<&'static str>,
    pub off: Vec<(&'static str, Off)>,
}

fn with(cfg: &Config, effect: &str, on: bool) -> Result<Config, ConfigError> {
    let mut out = cfg.clone();
    out.set(&format!("effects.{effect}"), toml::Value::Boolean(on))?;
    Ok(out)
}

pub fn full(entry: &MachineEntry, cfg: &Config) -> Result<Full, ConfigError> {
    let builds = |cfg: &Config| Sim::new(entry, cfg).map(|_| ());
    builds(cfg)?;
    let off = |name: &&str| cfg.get(&format!("effects.{name}")).is_ok_and(|v| v.as_bool() == Some(false));
    let mut open: Vec<&'static str> = physics().map(|(name, _)| name).filter(off).collect();
    let mut out = Full { config: cfg.clone(), on: Vec::new(), off: Vec::new() };
    // One may need another that comes later: round again while one more goes on.
    loop {
        let before = open.len();
        let mut left = Vec::new();
        for name in open {
            let trial = with(&out.config, name, true)?;
            match builds(&trial) {
                Ok(()) => (out.config, _) = (trial, out.on.push(name)),
                Err(e) => left.push((name, e)),
            }
        }
        if left.len() == before || left.is_empty() {
            for (name, e) in left {
                let trial = with(&out.config, name, true)?;
                let without = |other: &&&str| with(&trial, other, false).is_ok_and(|c| builds(&c).is_ok());
                let why = out.on.iter().find(without).map_or(Off::Refused(e), |other| Off::Excluded(other));
                out.off.push((name, why));
            }
            return Ok(out);
        }
        open = left.into_iter().map(|(name, _)| name).collect();
    }
}

/// How large an effect is that a config leaves out.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Size {
    /// At most this far, m, it moves the tool at rest at the cycle's targets; and its share of `ratings.settling_tolerance_m`.
    Tool(f64, Option<f64>),
    /// The same in rad, of a machine whose tool only turns, and `ratings.settling_tolerance_rad`.
    Turn(f64, Option<f64>),
    /// This torque, N m (N of a linear motor), at the motor it is largest at, and its share of the motor's rated torque.
    Torque(f64, bool, f64),
}

/// A physical effect the machine has a switch for and the config has off.
#[derive(Debug, Clone, PartialEq)]
pub struct LeftOut {
    pub effect: &'static str,
    /// `None`: only a run tells (`study`).
    pub size: Option<Size>,
}

impl LeftOut {
    /// "X beam sags under the carriage: 60.3 µm at the tool at rest (60 % of the settling tolerance)".
    pub fn text(&self, tr: &Translations) -> String {
        let name = tr.tr(&format!("effect-{}", self.effect)).to_string();
        let (key, value, unit, share) = match self.size {
            None => return name,
            Some(Size::Tool(m, share)) => ("left-out-tool", 1e6 * m, "µm", share),
            Some(Size::Turn(rad, share)) => ("left-out-tool", 1e6 * rad, "µrad", share),
            Some(Size::Torque(t, linear, share)) => {
                ("left-out-motor", t, if linear { "N" } else { "N m" }, Some(share))
            }
        };
        let size = format!("{} {unit} {}", crate::finding::shown(value), tr.tr(key));
        match share {
            Some(share) => format!("{name}: {size} ({:.0} % {})", 100.0 * share, tr.tr(&format!("{key}-share"))),
            None => format!("{name}: {size}"),
        }
    }
}

/// The lines that say it: one per effect whose size is known, the largest share first, and one that names the others.
pub fn left_out_lines(all: &[LeftOut], tr: &Translations) -> Vec<String> {
    let mut out: Vec<String> = all.iter().filter(|l| l.size.is_some()).map(|l| l.text(tr)).collect();
    let others: Vec<String> = all.iter().filter(|l| l.size.is_none()).map(|l| l.text(tr)).collect();
    if !others.is_empty() {
        out.push(tr.tr_arg("left-out-others", &others.join("; ")));
    }
    out
}

/// The physical effects `cfg` leaves out, without those another one that is on stands for, and what the machine at rest and
/// its data say about their sizes: how much further the tool stands off its motors with the effect than without at the
/// cycle's targets (`Machine::equilibrium`), half a gearbox's play, the torque of a friction.
pub fn left_out(entry: &MachineEntry, cfg: &Config) -> Result<Vec<LeftOut>, ConfigError> {
    let cfg = &crate::catalog::resolve(entry, cfg)?;
    let full = full(entry, cfg)?;
    let machine = (entry.build)(cfg)?;
    let start = crate::sim::start_pose(cfg, &*machine)?;
    let number = |v: &toml::Value| v.as_float().or_else(|| v.as_integer().map(|i| i as f64));
    let mut poses: Vec<Vec<f64>> = Vec::new();
    for segment in cfg.array("cycle.segment").unwrap_or(&Vec::new()) {
        let target: Option<Vec<f64>> =
            segment.get("target").and_then(|t| t.as_array()).and_then(|t| t.iter().map(number).collect());
        poses.extend(target.filter(|t| t.len() == start.len() && !poses.contains(t)));
    }
    if poses.is_empty() {
        poses.push(start);
    }
    let ways = Ways::new(&*machine, &poses[0]);
    let rest = vec![0.0; machine.motors().len()];
    let stand = |cfg: &Config| -> Vec<Option<Vec<f64>>> {
        poses.iter().map(|pose| deflection(entry, cfg, pose, &rest)).collect()
    };
    let (plain, all) = (stand(cfg), std::cell::OnceCell::new());
    // The farthest the tool goes from one to the other.
    let between = |with: &[Option<Vec<f64>>], without: &[Option<Vec<f64>>]| -> Option<f64> {
        let mut most: f64 = 0.0;
        for ((pose, a), b) in poses.iter().zip(with).zip(without) {
            let off: Vec<f64> = a.as_ref()?.iter().zip(b.as_ref()?).map(|(a, b)| a - b).collect();
            most = worse(most, length(&ways.of(pose, &off)));
        }
        Some(most)
    };
    // How far the tool goes as each motor's gearbox turns `play` at its output, all to the bad side.
    let play = |of: &dyn Fn(&Config) -> f64| -> Option<f64> {
        let mut most: f64 = 0.0;
        for pose in &poses {
            let mut at = vec![0.0; rest.len()];
            machine.inverse(pose, &mut at);
            // Where the motors put the tool: an axis none of them drives (a cylinder's) stands elsewhere at the pose.
            let mut here = pose.clone();
            machine.forward(&at, &mut here);
            let mut sum = 0.0;
            for (k, motor) in machine.motors().iter().enumerate() {
                let own = crate::catalog::motor_config(cfg, motor.id).ok()?;
                let turn = of(&own) * own.f64("gearbox.ratio").unwrap_or(1.0);
                let (mut turned, mut there) = (at.clone(), pose.clone());
                turned[k] += turn;
                machine.forward(&turned, &mut there);
                sum += length(&ways.of(pose, &there.iter().zip(&here).map(|(a, b)| a - b).collect::<Vec<_>>()));
            }
            most = worse(most, sum);
        }
        Some(most)
    };
    let torque = |of: &dyn Fn(&Config) -> f64| -> Option<Size> {
        let each = machine.motors().iter().enumerate().filter_map(|(k, motor)| {
            let own = crate::catalog::motor_config(cfg, motor.id).ok()?;
            let (torque, rated) = (of(&own), own.positive("drive.rated_torque_nm").ok()?);
            (torque > 0.0).then_some(Size::Torque(torque, machine.motor_linear(k), torque / rated))
        });
        let share = |s: &Size| if let Size::Torque(.., share) = s { *share } else { 0.0 };
        each.max_by(|a, b| share(a).total_cmp(&share(b)))
    };
    let of = |cfg: &Config, key: &str| cfg.f64(key).unwrap_or(0.0);
    let size = |name: &str| -> Option<Size> {
        let moved = match name {
            "gearbox_drag" => return torque(&|own| of(own, "gearbox.no_load_torque_nm")),
            "motor_stiction" => {
                return torque(&|own| of(own, "motor.friction_breakaway_nm") - of(own, "motor.friction_coulomb_nm"));
            }
            "gearbox_backlash" => play(&|own| 0.5 * of(own, "gearbox.backlash_rad")),
            // Beyond a hard play: the band in which the flanks' stiffness rises holds half of itself more, and the loop.
            "gearbox_lost_motion" => {
                play(&|own| 0.5 * (of(own, "gearbox.lost_motion_band_rad") + of(own, "gearbox.hysteresis_rad")))
            }
            _ => {
                let alone = with(cfg, name, true).ok()?;
                // One that needs others: what is missing where it is left out of all.
                if Sim::new(entry, &alone).is_ok() {
                    between(&stand(&alone), &plain)
                } else {
                    between(all.get_or_init(|| stand(&full.config)), &stand(&with(&full.config, name, false).ok()?))
                }
            }
        };
        // Less than a hundredth of a micrometre is nothing at rest: what it does shows only in motion.
        let moved = moved.filter(|m| *m > 1e-8)?;
        let share = |key: &str| cfg.positive(key).ok().map(|limit| moved / limit);
        Some(match ways.angle {
            true => Size::Turn(moved, share("ratings.settling_tolerance_rad")),
            false => Size::Tool(moved, share("ratings.settling_tolerance_m")),
        })
    };
    let refused = full.off.iter().filter(|(_, why)| matches!(why, Off::Refused(_)));
    let mut out: Vec<LeftOut> = full.on.iter().map(|name| LeftOut { effect: name, size: size(name) }).collect();
    let share = |l: &LeftOut| match l.size {
        Some(Size::Tool(_, share) | Size::Turn(_, share)) => share.unwrap_or(0.0),
        Some(Size::Torque(.., share)) => share,
        None => -1.0,
    };
    out.sort_by(|a, b| share(b).total_cmp(&share(a)));
    out.extend(refused.map(|(name, _)| LeftOut { effect: name, size: None }));
    // A choice, not physics; but a cutting force somebody has set and the switch leaves out is said first.
    let set = crate::process::KEYS.iter().any(|key| of(cfg, key) != 0.0);
    if set && !cfg.bool("effects.process_force").unwrap_or(false) {
        out.insert(0, LeftOut { effect: "process_force", size: None });
    }
    Ok(out)
}

type Judged = (CycleLoad, Vec<Verdict>);

fn run(entry: &MachineEntry, cfg: &Config) -> Result<Judged, ConfigError> {
    let mut sim = Sim::new(entry, cfg)?;
    let load = analyse_cycle_with(&mut sim, false).map_err(|e| sim.told(e))?;
    let judged = verdicts(cfg, &load)?;
    Ok((load, judged))
}

/// These judge whether the simulated warm start has settled, not the machine.
const OF_THE_RUN: [&str; 2] = ["thermal-warm-start", "thermal-cycle-repeat"];

/// Of all verdicts on the machine both runs have, the one whose use of its limit changes most, and by how much.
fn share(nominal: &[Verdict], other: &[Verdict]) -> Option<(&'static str, f64)> {
    let changes = other.iter().filter(|v| !OF_THE_RUN.contains(&v.check)).filter_map(|v| {
        let was = utilisation(nominal.iter().find(|n| (n.check, n.motor) == (v.check, v.motor))?);
        let now = utilisation(v);
        // Both without end, or a limit of nothing kept: no change. A figure that has stopped being a number is the worst.
        let change = if was == now || was.is_nan() { 0.0 } else { now - was };
        Some((v.check, if change.is_nan() { f64::INFINITY } else { change }))
    });
    changes.max_by(|a, b| a.1.abs().total_cmp(&b.1.abs()))
}

/// The cycle as the config has it against the cycle with full physics. `assumed`: the config's keys that rest on an
/// estimate or a placeholder (`provenance::Provenance::assumed`).
pub fn study(entry: &MachineEntry, cfg: &Config, assumed: &[&str]) -> Result<Findings, ConfigError> {
    let full = full(entry, cfg)?;
    // Alone where the machine takes it alone, else what is missing when it is left out of all.
    let mut runs = vec![cfg.clone(), full.config.clone()];
    let mut left_out = Vec::new();
    for name in &full.on {
        let alone = with(cfg, name, true)?;
        let takes = Sim::new(entry, &alone).is_ok();
        left_out.push(!takes);
        runs.push(if takes { alone } else { with(&full.config, name, false)? });
    }
    let mut done = on_all_cores(runs.len(), |i| run(entry, &runs[i])).into_iter();
    let (nominal, judged) = done.next().expect("two at least")?;
    let after = done.next().expect("two at least");

    let machine = (entry.build)(&crate::catalog::resolve(entry, cfg)?)?;
    let mut out = Findings::new("full-title");
    let id = |motor: Option<usize>| motor.map_or(String::new(), |k| nominal.motors[k].id.clone());
    match &after {
        Ok((load, now)) => {
            for v in now {
                let was = judged.iter().find(|n| (n.check, n.motor) == (v.check, v.motor));
                let mut row = Finding { check: true, ..Finding::new(v.check, id(v.motor), v.value, "") };
                (row.limit, row.ok, row.before) = (Some(v.limit), Some(v.ok), was.map(|w| w.value));
                row.note = match was.map(|w| w.ok) {
                    None => "full-new",
                    Some(true) if !v.ok => "full-fails-now",
                    Some(false) if v.ok => "full-passes-now",
                    _ => "",
                };
                out.rows.push(row);
            }
            let mut figure = |quantity, of: &str, unit, was: f64, now: f64| {
                out.rows.push(Finding { before: Some(was), ..Finding::new(quantity, of, now, unit) });
            };
            figure("full_cycle_time", "", "s", nominal.duration, load.duration);
            let energy = supply_energy(&full.config, load);
            figure("full_energy", "", "J", supply_energy(cfg, &nominal), energy);
            figure("full_path_error_peak", "", "m", nominal.path_error_peak, load.path_error_peak);
            figure("full_path_error_rms", "", "m", nominal.path_error_rms, load.path_error_rms);
            figure("full_tracking_error_peak", "", "m", nominal.tracking_error_peak, load.tracking_error_peak);
            for (k, (was, now)) in nominal.motors.iter().zip(&load.motors).enumerate() {
                let unit = if machine.motor_linear(k) { "N" } else { "N m" };
                figure("full_rms_torque", &now.id, unit, was.rms_torque, now.rms_torque);
                figure("full_winding_rise", &now.id, "K", was.winding_rise, now.winding_rise);
            }
        }
        Err(e) => {
            let mut row = Finding::new("full_cycle_time", "", f64::NAN, "s");
            (row.before, row.ok) = (Some(nominal.duration), Some(false));
            out.rows.push(row);
            out.note("full-note-no-cycle", e.detail());
        }
    }

    let mut shares = Vec::new();
    for ((name, run), left_out) in full.on.iter().zip(done).zip(left_out) {
        // Left out of all, the change is the other way round.
        let change = match (&run, &after) {
            (Ok((_, without)), Ok((_, all))) if left_out => share(without, all),
            (Ok((_, now)), _) if !left_out => share(&judged, now),
            (Err(e), _) => {
                out.note("full-note-effect-no-cycle", format!("{name}: {}", e.detail()));
                None
            }
            _ => None,
        };
        let (check, change) = change.unwrap_or(("", f64::NAN));
        let mut row = Finding::new("full_effect_share", format!("effect-{name}"), change, "1");
        // A share of no change has no verdict it falls on.
        row.note = if change == 0.0 { "" } else { check };
        shares.push(row);
    }
    let size = |r: &Finding| if r.value.is_nan() { f64::INFINITY } else { r.value.abs() };
    shares.sort_by(|a, b| size(b).total_cmp(&size(a)));
    out.rows.extend(shares);

    for (name, why) in &full.off {
        match why {
            Off::Excluded(other) => out.note("full-note-excluded", format!("{name} / {other}")),
            Off::Refused(ConfigError::Missing(key)) => out.note("full-note-missing", format!("{name}: {key}")),
            Off::Refused(e) => out.note("full-note-refused", format!("{name}: {}", e.detail())),
        }
    }
    for (name, values) in physics().filter(|(name, _)| full.on.contains(name)) {
        let rests: Vec<&str> =
            assumed.iter().copied().filter(|key| values.iter().any(|start| key.starts_with(start))).collect();
        if !rests.is_empty() {
            out.note("full-note-estimates", format!("{name}: {}", rests.join(", ")));
        }
    }
    if full.on.is_empty() {
        out.note("full-note-none", "");
    }
    out.note("full-note-choices", "");
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Utilisations by hand: "motor-peak" 0.5 to 0.8, the "motor-thermal" 90 K of 100 to 70 K, a life of 20000 h asked for
    /// (at least) 40000 h to 25000 h, 0.5 to 0.8 as well but a hair less: the first is the largest change, +0.3.
    #[test]
    fn the_verdict_that_moves_most_is_an_effects_share() {
        let v = |check, value, limit| Verdict { check, motor: None, value, limit, ok: true };
        let nominal = [v("motor-peak", 0.5, 1.0), v("motor-thermal", 90.0, 100.0), v("guide-life", 40000.0, 20000.0)];
        let with = [v("motor-peak", 0.8, 1.0), v("motor-thermal", 70.0, 100.0), v("guide-life", 25100.0, 20000.0)];
        let (check, change) = share(&nominal, &with).unwrap();
        assert!(check == "motor-peak" && (change - 0.3).abs() < 1e-12, "{check} {change}");
        assert_eq!(share(&nominal, &nominal).unwrap().1, 0.0);
        // A verdict only the second run has is no change of one; a figure that is no number is the largest there is.
        assert_eq!(share(&nominal[..1], &with[1..]), None);
        assert_eq!(share(&nominal, &[v("motor-peak", f64::NAN, 1.0)]), Some(("motor-peak", f64::INFINITY)));
    }

    #[test]
    fn the_list_is_read_in_its_order_and_names_each_switch_once() {
        let names: Vec<&str> = physics().map(|(name, _)| name).collect();
        assert_eq!(names.len(), EFFECTS["physics"].as_table().unwrap().len());
        assert_eq!((names[0], kind("gravity"), kind("crash")), ("gravity", Some(Kind::Physics), Some(Kind::Choice)));
        assert!(names.iter().all(|n| kind(n) == Some(Kind::Physics)) && kind("no_such_switch").is_none());
    }
}
