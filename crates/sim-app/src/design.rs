//! From a task to a machine, in the app: the task as a form (`TaskForm`), and what is taken over from the design search,
//! from "why?" and from the searches for the best order and place (`TakeOver`). The computations are
//! `sim_components::{synthesis, why, order}`; they run as jobs of `search_views::Views`.

use crate::model::{Inputs, Message};
use crate::search_views::supplies;
use sim_components::order::Goal;
use sim_components::synthesis::{self, Design, Effort, Parts, Proposal};
use sim_components::task::Task;
use sim_core::{Config, ConfigError, MachineEntry};
use sim_machines::MACHINES;
use std::sync::Mutex;

/// A task as the form holds it, for `Task::parse`: millimetres where the panel shows millimetres are metres here.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct TaskForm {
    pub pick: [f64; 3],
    pub place: [f64; 3],
    /// How the part lies about z at the pick and at the place, degrees; both 0: the task asks for no turn.
    pub pick_deg: f64,
    pub place_deg: f64,
    pub lift_m: f64,
    pub dwell_s: f64,
    pub payload_kg: f64,
    pub per_min: f64,
    /// How near the tool has to be when a dwell starts, m; 0: not judged.
    pub accuracy_m: f64,
    /// The room the machine has to fit into, by its middle and its size.
    pub room: Option<[[f64; 3]; 2]>,
    /// A task file in place of the fields; "" for the fields.
    pub file: String,
    /// The ids of the machines tried; none: every one that has laws of size.
    #[serde(deserialize_with = "machine_ids")]
    pub machines: Vec<&'static str>,
    /// The full search in place of the quick one.
    pub thorough: bool,
    pub goal: Goal,
}

impl Default for TaskForm {
    fn default() -> Self {
        Self {
            pick: [-0.15, 0.0, 0.0],
            place: [0.15, 0.0, 0.0],
            pick_deg: 0.0,
            place_deg: 0.0,
            lift_m: 0.025,
            dwell_s: 0.035,
            payload_kg: 1.0,
            per_min: 90.0,
            accuracy_m: 0.0,
            room: None,
            file: String::new(),
            machines: Vec::new(),
            thorough: false,
            goal: Goal::Cycle,
        }
    }
}

/// The table to put under the machine, and what its profiles are chosen for.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct StandForm {
    /// Length, width and height, m.
    pub size: [f64; 3],
    pub profile: String,
    /// The limits a profile has to keep: the lowest frequency on the stand, Hz, and the beam's deflection, m.
    pub least_hz: f64,
    pub most_deflection_m: f64,
}

impl Default for StandForm {
    fn default() -> Self {
        Self { size: [1.2, 0.8, 0.9], profile: "8 80x80".into(), least_hz: 15.0, most_deflection_m: 1e-4 }
    }
}

/// The ids of an autosave (`draft`) that are still machines'.
fn machine_ids<'de, D: serde::Deserializer<'de>>(from: D) -> Result<Vec<&'static str>, D::Error> {
    let ids: Vec<String> = serde::Deserialize::deserialize(from)?;
    Ok(ids.iter().filter_map(|id| sim_machines::find(id)).map(|m| m.id).collect())
}

/// The machines that can be designed: those with laws of size.
pub fn designable() -> impl Iterator<Item = &'static MachineEntry> {
    MACHINES.iter().copied().filter(|m| !m.design.is_empty())
}

fn refused(e: ConfigError) -> Message {
    (e.key(), e.detail().to_string())
}

impl TaskForm {
    /// The task file the form stands for.
    pub fn text(&self) -> String {
        let mut out = format!(
            "pick = {:?}\nplace = {:?}\nlift_m = {:?}\ndwell_s = {:?}\npayload_kg = {:?}\nrate_per_min = {:?}\nmount = \"free\"\n",
            self.pick, self.place, self.lift_m, self.dwell_s, self.payload_kg, self.per_min
        );
        if self.pick_deg != 0.0 || self.place_deg != 0.0 {
            out += &format!("pick_deg = {:?}\nplace_deg = {:?}\n", self.pick_deg, self.place_deg);
        }
        if self.accuracy_m > 0.0 {
            out += &format!("accuracy_m = {:?}\n", self.accuracy_m);
        }
        if let Some([centre, size]) = self.room {
            out += &format!("[space]\ncentre_m = {centre:?}\nsize_m = {size:?}\n");
        }
        out
    }

    pub fn task(&self) -> Result<Task, Message> {
        let file = self.file.trim();
        if file.is_empty() {
            return Task::parse(&self.text()).map_err(|e| ("ui-design-bad-task", e));
        }
        let bytes = sim_core::files::read(file).map_err(|e| ("ui-file-unreadable", format!("{file}: {e}")))?;
        let text = sim_components::import::decode(&bytes);
        let text = sim_core::upgrade::read(sim_core::upgrade::Kind::Task, text, file);
        Task::parse(&text).map_err(|e| ("ui-file-line", format!("{file}: {e}")))
    }
}

/// What a design search answered, with the task it was for.
pub struct Designed {
    pub task: Task,
    pub found: Design,
}

/// The design search of the form, with the search tab's motors (supply, maker, series, gearboxes). What it has simulated
/// goes into `seen`, and `first` has a result on the way: at the first machine that does the task, and again whenever
/// twice as many were simulated.
pub fn design(
    inputs: &Inputs,
    seen: &Mutex<Vec<Proposal>>,
    first: &Mutex<Option<Designed>>,
) -> Result<Designed, Message> {
    let form = &inputs.task;
    let task = form.task()?;
    let machines: Vec<_> = designable()
        .filter(|m| form.machines.is_empty() || form.machines.contains(&m.id))
        .map(|m| (m, m.config()))
        .collect();
    let at = supplies(&inputs.search.vendor, &inputs.supply);
    if at.is_empty() {
        return Err(("ui-search-bad-supply", inputs.supply.clone()));
    }
    let series = inputs.series.trim();
    let parts = Parts {
        supplies: &|_: &Config| at.clone(),
        wanted: &|article: &str| article.starts_with(series),
        gearboxes: Some(inputs.gearboxes.trim()).filter(|g| !g.is_empty()),
        prices: None,
    };
    let effort = if form.thorough { Effort::default() } else { Effort::quick() };
    let judged = std::cell::Cell::new(0);
    let tell = |more: &[Proposal]| {
        let mut seen = seen.lock().unwrap_or_else(|e| e.into_inner());
        seen.extend_from_slice(more);
        if seen.len() < 2 * judged.get() || !seen.iter().any(|p| p.meets(&task)) {
            return;
        }
        judged.set(seen.len());
        let all = seen.clone();
        drop(seen);
        let found = synthesis::judge(&task, all, false);
        *first.lock().unwrap_or_else(|e| e.into_inner()) = Some(Designed { task: task.clone(), found });
    };
    let found = synthesis::design(&task, &machines, &parts, effort, &tell).map_err(refused)?;
    Ok(Designed { task, found })
}

/// What of the found goes into the config or becomes the machine shown.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TakeOver {
    /// A single change of "why?", by its place in the answer.
    Lever(usize),
    Order,
    Place,
    /// The table of `Inputs::stand` under the machine.
    Stand,
    /// A profile of the choice, by its place in it.
    Profile(usize),
    /// A machine element of the last search, by its place in it.
    Element(usize),
    /// A proposal of the design search, by its place in `Design::all`: opened as the machine shown.
    Proposal(usize),
    /// What a study of the commissioning tab found (`practice`).
    Study(crate::search_views::ViewJob),
    /// A variant of the project, by its place in the file: opened as the machine shown.
    Variant(usize),
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A part picked at 15 degrees and placed at 90; without angles the task asks for none.
    #[test]
    fn the_form_says_how_the_part_lies() {
        assert!(TaskForm::default().task().unwrap().angles.is_empty());
        let turned = TaskForm { pick_deg: 15.0, place_deg: 90.0, ..TaskForm::default() }.task().unwrap();
        assert_eq!(turned.angles, [[15f64.to_radians(), 90f64.to_radians()]]);
    }
}
