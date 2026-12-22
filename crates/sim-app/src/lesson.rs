//! The guided lessons (`lessons/*.toml`): short courses of steps, each a machine set up in one way, what to look at
//! there and what is measured. Every claim a step's text makes stands in the file as numbers (`Claim`) that a test
//! measures anew, so that no text outlives the simulation it tells of. The words are in the translation files:
//! `lesson-<id>` its title, `lesson-<id>-<n>` a step's text and `lesson-<id>-<n>-done` what is said once a step's
//! `goal` is met.

use serde::Deserialize;
use sim_components::Sim;
use sim_components::ability::{Quantity, body, limits};
use sim_components::analysis::{analyse_cycle, record_cycle};
use sim_core::{Config, ConfigError, MachineEntry};
use std::sync::OnceLock;

/// What a step can measure, with its unit; its name is the translation key `lesson-measure-<name>`.
pub const MEASURES: [(&str, &str); 16] = [
    ("cycle-time", "s"),
    ("peak-torque", "N m"),
    ("rms-torque", "N m"),
    ("motor-speed", "rad/s"),
    ("winding-rise", "K"),
    ("swing", "m"),
    ("lag", "m"),
    ("off-target", "m"),
    ("frequency", "Hz"),
    ("inertia-ratio", ""),
    ("speed-x", "m/s"),
    ("speed-y", "m/s"),
    ("speed-least", "m/s"),
    ("force-x", "N"),
    // What the motors feel of the machine when the tool speeds up along x: the force they push with over the
    // acceleration they give.
    ("moved-mass", "kg"),
    ("acceleration-least", "m/s^2"),
];

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Lesson {
    #[serde(skip)]
    pub id: &'static str,
    /// The machine of every step that names none of its own.
    pub machine: String,
    /// Config values of every step, by their dotted keys, over the machine's own.
    #[serde(default)]
    pub set: toml::Table,
    pub step: Vec<Step>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Step {
    pub machine: Option<String>,
    /// Config values of this step alone, over the lesson's.
    #[serde(default)]
    pub set: toml::Table,
    /// The scene's parts lit, by their ids.
    #[serde(default)]
    pub highlight: Vec<String>,
    /// Where the camera looks from: degrees round the machine and up.
    pub camera: Option<[f32; 2]>,
    /// The body drawn at the tool (`ability::Quantity`), "velocity", "acceleration", "force" or "stiffness".
    pub ability: Option<String>,
    /// The machine runs its cycle; without it stands where it starts.
    #[serde(default)]
    pub cycle: bool,
    /// What is measured and told, names of `MEASURES`.
    #[serde(default)]
    pub show: Vec<String>,
    #[serde(default)]
    pub claim: Vec<Claim>,
    pub goal: Option<Goal>,
}

/// What a step's text says of its numbers: how many times the one of step `against` (from 1) this step's is, or with
/// none the number itself.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Claim {
    pub measure: String,
    #[serde(default)]
    pub against: usize,
    pub least: f64,
    pub most: f64,
}

/// What the learner has to reach by turning one value: `measure` at most or at least so much.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Goal {
    pub key: String,
    /// The value's translation key and unit as the slider shows them.
    pub label: String,
    pub unit: String,
    pub min: f64,
    pub max: f64,
    pub measure: String,
    pub at_most: Option<f64>,
    pub at_least: Option<f64>,
    /// A value that reaches it, for the test and for "Show me".
    pub solution: f64,
}

impl Goal {
    pub fn met(&self, value: f64) -> bool {
        self.at_most.is_none_or(|v| value <= v) && self.at_least.is_none_or(|v| value >= v)
    }
}

macro_rules! lessons {
    ($($id:literal),* $(,)?) => { &[$(($id, include_str!(concat!("../../../lessons/", $id, ".toml")))),*] };
}

const FILES: &[(&str, &str)] = lessons!(
    "axis-and-motor",
    "gear-ratio",
    "inertia-ratio",
    "belt-swings",
    "jerk-and-shaper",
    "feedforward",
    "singularity",
    "parallel-is-fast",
    "backlash",
    "warm-motor",
);

/// The lessons, in the order they are best taken.
pub fn lessons() -> &'static [Lesson] {
    static LESSONS: OnceLock<Vec<Lesson>> = OnceLock::new();
    LESSONS.get_or_init(|| {
        let read = |(id, text): &(&'static str, &str)| {
            let mut lesson: Lesson = toml::from_str(text).unwrap_or_else(|e| panic!("lessons/{id}.toml: {e}"));
            lesson.id = id;
            lesson
        };
        FILES.iter().map(read).collect()
    })
}

impl Lesson {
    /// The machine of step `i` and its config.
    pub fn setting(&self, i: usize) -> Result<(&'static MachineEntry, Config), ConfigError> {
        let step = &self.step[i];
        let id = step.machine.as_ref().unwrap_or(&self.machine);
        let entry = sim_machines::find(id).ok_or_else(|| ConfigError::Invalid(id.clone()))?;
        let mut cfg = entry.config();
        // The lesson's own values are those of its machine.
        let own = step.machine.is_none().then_some(&self.set).into_iter().flatten();
        for (key, value) in own.chain(&step.set) {
            cfg.set(key, value.clone())?;
        }
        Ok((entry, cfg))
    }

    /// The step whose setting `i` is compared with, by its first claim.
    pub fn against(&self, i: usize) -> Option<usize> {
        self.step[i].claim.iter().find_map(|c| c.against.checked_sub(1))
    }
}

impl Step {
    pub fn ability(&self) -> Option<Quantity> {
        let name = self.ability.as_ref()?;
        Quantity::ALL.into_iter().find(|q| q.key().trim_start_matches("ability-") == name)
    }
}

/// The measures `names` of `entry` with `cfg`, in their units (`MEASURES`). The cycle is run where one needs it.
pub fn measure(entry: &MachineEntry, cfg: &Config, names: &[&str]) -> Result<Vec<f64>, ConfigError> {
    let sim = Sim::new(entry, cfg)?;
    let pose = cfg.f64s("start.pose")?;
    let invalid = |name: &str| ConfigError::Invalid(name.into());
    let ability = |of: Quantity| {
        body(&*sim.machine, &pose, &limits(&sim), of).ok_or_else(|| ConfigError::Invalid(of.key().into()))
    };
    let mut load = None;
    let mut out = Vec::new();
    for name in names {
        let still = match *name {
            "frequency" => Some(sim.machine.modes(&pose).first().ok_or_else(|| invalid(name))?.hz),
            "inertia-ratio" => {
                let trains = sim.machine.trains(&pose);
                let share = trains.first().copied().flatten().ok_or_else(|| invalid(name))?.load_share;
                Some(share / (1.0 - share))
            }
            "speed-x" => Some(ability(Quantity::Velocity)?.along[0]),
            "speed-y" => Some(ability(Quantity::Velocity)?.along[1]),
            "speed-least" => Some(ability(Quantity::Velocity)?.least),
            "acceleration-least" => Some(ability(Quantity::Acceleration)?.least),
            "force-x" => Some(ability(Quantity::Force)?.along[0]),
            "moved-mass" => Some(ability(Quantity::Force)?.along[0] / ability(Quantity::Acceleration)?.along[0]),
            "swing" => Some(swing(entry, cfg, &sim)?),
            _ => None,
        };
        if let Some(value) = still {
            out.push(value);
            continue;
        }
        if load.is_none() {
            load = Some(analyse_cycle(&mut Sim::new(entry, cfg)?).map_err(|e| invalid(e.key))?);
        }
        let Some(load) = &load else { continue };
        let most = |of: fn(&sim_components::analysis::MotorLoad) -> f64| load.motors.iter().map(of).fold(0.0, f64::max);
        out.push(match *name {
            "cycle-time" => load.duration,
            "peak-torque" => most(|m| m.peak_torque),
            "rms-torque" => most(|m| m.rms_torque),
            "motor-speed" => most(|m| m.peak_speed),
            "winding-rise" => most(|m| m.winding_rise),
            "lag" => load.tracking_error_peak,
            "off-target" => load.dwell_error_peak,
            _ => return Err(invalid(name)),
        });
    }
    Ok(out)
}

/// How far the tool swings after it should stand, m: over every stop of the cycle the most of highest less lowest place
/// of an axis in m while its setpoint stands still.
fn swing(entry: &MachineEntry, cfg: &Config, sim: &Sim) -> Result<f64, ConfigError> {
    let signals = sim.signal_infos();
    let column = |id: String| signals.iter().position(|s| s.id == id);
    let rows = record_cycle(entry, cfg)?;
    let mut most = 0.0f64;
    for axis in sim.machine.axes().iter().filter(|a| a.unit == "m") {
        let at = |what: &str| column(format!("axis.{}.{what}", axis.id));
        let (Some(place), Some(wanted)) = (at("position"), at("position_setpoint")) else { continue };
        let mut span: Option<(f64, f64)> = None;
        for pair in rows.windows(2) {
            span = ((pair[1][wanted] - pair[0][wanted]).abs() < 1e-9).then(|| {
                let (low, high) = span.unwrap_or((f64::INFINITY, f64::NEG_INFINITY));
                (low.min(pair[1][place]), high.max(pair[1][place]))
            });
            most = span.map_or(most, |(low, high)| most.max(high - low));
        }
    }
    Ok(most)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every lesson reads, its machines take its values, and what a text says is so: each claim measured, each goal
    /// open at the start and met by its solution.
    #[test]
    fn every_claim_of_the_lessons_holds() {
        let mut wrong = Vec::new();
        std::thread::scope(|scope| {
            let jobs: Vec<_> = lessons().iter().map(|lesson| scope.spawn(move || claims(lesson))).collect();
            jobs.into_iter().for_each(|job| wrong.extend(job.join().unwrap()));
        });
        assert!(wrong.is_empty(), "\n{}", wrong.join("\n"));
    }

    /// Every title, step, goal reached and measure has its words in every language.
    #[test]
    fn every_lesson_has_its_words() {
        for lang in sim_machines::LANGUAGES {
            let tr = crate::model::Model::new(sim_machines::MACHINES[0], lang).tr;
            for lesson in lessons() {
                let mut keys = vec![format!("lesson-{}", lesson.id)];
                for (i, step) in lesson.step.iter().enumerate() {
                    keys.push(format!("lesson-{}-{}", lesson.id, i + 1));
                    if let Some(goal) = &step.goal {
                        keys.extend([format!("lesson-{}-{}-done", lesson.id, i + 1), goal.label.clone()]);
                    }
                    assert!(step.show.iter().all(|m| MEASURES.iter().any(|(name, _)| name == m)), "{}", lesson.id);
                }
                keys.extend(MEASURES.iter().map(|(name, _)| format!("lesson-measure-{name}")));
                for key in keys {
                    assert!(tr.has(&key), "{lang}: {key}");
                }
            }
        }
    }

    fn claims(lesson: &Lesson) -> Vec<String> {
        let mut wrong = Vec::new();
        let at = |i: usize, name: &str, change: Option<(&str, f64)>| {
            let (entry, mut cfg) = lesson.setting(i).unwrap();
            if let Some((key, value)) = change {
                cfg.set(key, toml::Value::Float(value)).unwrap();
            }
            let found = measure(entry, &cfg, &[name]);
            found.unwrap_or_else(|e| panic!("{} step {}: {name}: {e:?}", lesson.id, i + 1))[0]
        };
        for (i, step) in lesson.step.iter().enumerate() {
            let here = format!("{} step {}", lesson.id, i + 1);
            let (entry, cfg) = lesson.setting(i).unwrap();
            let sim = Sim::new(entry, &cfg).unwrap();
            let mut scene = sim_core::Scene::default();
            sim.machine.scene(&sim.state, &mut scene);
            for id in step.highlight.iter().filter(|id| scene.parts.iter().all(|p| p.id != **id)) {
                let ids: std::collections::BTreeSet<_> = scene.parts.iter().map(|p| p.id).collect();
                wrong.push(format!("{here}: no part {id} among {ids:?}"));
            }
            if step.ability.is_some() && step.ability().is_none() {
                wrong.push(format!("{here}: no ability {:?}", step.ability));
            }
            for name in &step.show {
                println!("{here}: {name} = {}", at(i, name, None));
            }
            for claim in &step.claim {
                let other = claim.against.checked_sub(1).map_or(1.0, |k| at(k, &claim.measure, None));
                let ratio = at(i, &claim.measure, None) / other;
                println!("{here}: {} {ratio} times step {}", claim.measure, claim.against);
                if !(ratio >= claim.least && ratio <= claim.most) {
                    wrong.push(format!(
                        "{here}: {} is {ratio} times, not {}..{}",
                        claim.measure, claim.least, claim.most
                    ));
                }
            }
            if let Some(goal) = &step.goal {
                let (start, solved) =
                    (at(i, &goal.measure, None), at(i, &goal.measure, Some((&goal.key, goal.solution))));
                println!("{here}: goal {} from {start} to {solved}", goal.measure);
                if goal.met(start) || !goal.met(solved) {
                    wrong.push(format!("{here}: the goal goes from {start} to {solved}"));
                }
            }
        }
        wrong
    }
}
