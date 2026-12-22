//! The machine shown as a schematic being edited (`crate::schematic` has the changes). The text drawn may be half built:
//! the machine shown runs on as it was, the parser's error stands at its node, and as soon as the text is a machine
//! again it takes the place of the one shown, not yet saved.

use super::*;
use crate::schematic::{self, Reason};

/// How many changes the schematic takes back.
const STEPS: usize = 100;

/// The axes the editor offers to put on: a label key, the machine file they come from and their id there.
pub const AXES: [(&str, &str, &str); 4] = [
    ("schematic-axis-belt", include_str!("../../../../machines/xyz-portal.toml"), "y"),
    ("schematic-axis-screw", include_str!("../../../../machines/screw-portal.toml"), "z"),
    ("schematic-axis-rack", include_str!("../../../../machines/rack-gantry.toml"), "x"),
    ("schematic-axis-turning", include_str!("../../../../machines/portal-c.toml"), "c"),
];

/// The machine file being drawn.
pub struct Drawing {
    pub text: String,
    pub nodes: Vec<schematic::Node>,
    /// The node whose values are shown.
    pub selected: Option<String>,
    /// Why the text is no machine: the node it is about, where it names one, and the reason.
    pub refused: Option<(Option<String>, Reason)>,
    /// What each node still lacks.
    pub lacks: Vec<(String, Reason)>,
    /// The config the text last had the values of: what the panels change after that goes into the text too.
    at: Config,
    undone: Vec<String>,
    redone: Vec<String>,
}

impl Drawing {
    pub fn can_undo(&self) -> bool {
        !self.undone.is_empty()
    }

    pub fn can_redo(&self) -> bool {
        !self.redone.is_empty()
    }
}

/// One change of the schematic, or of what of it is shown.
#[derive(Debug, Clone, PartialEq)]
pub enum Draw {
    Open,
    Close,
    Select(Option<String>),
    Undo,
    Redo,
    /// A node's field, as TOML text; `None` takes it away.
    Field(String, &'static str, Option<String>),
    /// A value of the config by its path.
    Path(String, String),
    /// A part of a motor's own (`parts.<motor>`): the motor, the key and the article.
    Part(String, &'static str, String),
    Move(String, [f32; 2]),
    Add(&'static str),
    Remove(Vec<String>),
    /// An axis with everything that makes it one.
    RemoveAxis(String),
    Rename(String, String),
    /// An assembly's text on a body (on the frame where `None`), standing up or level.
    Insert(String, Option<String>, bool),
}

impl Model {
    /// The schematic's change. Whether another machine is shown now.
    pub fn draw(&mut self, what: Draw) -> bool {
        match what {
            Draw::Open => return self.open_drawing(),
            Draw::Close => {
                self.drawing = None;
                return false;
            }
            Draw::Select(id) => {
                if let Some(d) = &mut self.drawing {
                    d.selected = id;
                }
                return false;
            }
            _ => {}
        }
        let Some(mut d) = self.drawing.take() else { return false };
        // What the panels changed since goes into the text first.
        let mut text = std::mem::take(&mut d.text);
        for (path, value) in self.config.leaves() {
            if !path.starts_with("machine.") && d.at.get(&path).ok() != Some(&value) {
                text = schematic::set_path(&text, &path, &value.to_string()).unwrap_or(text);
            }
        }
        d.at = self.config.clone();
        let moved = matches!(what, Draw::Move(..));
        let mut selected = d.selected.clone();
        let next = match what {
            Draw::Undo => Ok(d.undone.pop().map_or_else(
                || text.clone(),
                |old| {
                    d.redone.push(text.clone());
                    old
                },
            )),
            Draw::Redo => Ok(d.redone.pop().map_or_else(
                || text.clone(),
                |new| {
                    d.undone.push(text.clone());
                    new
                },
            )),
            ref edit => changed(&text, edit, &mut selected).inspect(|new| {
                if *new != text {
                    d.undone.push(text.clone());
                    d.redone.clear();
                    if d.undone.len() > STEPS {
                        d.undone.remove(0);
                    }
                }
            }),
        };
        let replaced = match next {
            Ok(new) => {
                (d.text, d.selected) = (new, selected);
                self.take_drawing(&mut d, moved)
            }
            Err((key, what)) => {
                d.text = text;
                self.say((key, what));
                false
            }
        };
        self.drawing = Some(d);
        replaced
    }

    /// Opens the schematic of the machine shown: a machine file's. A machine of a crate has none.
    fn open_drawing(&mut self) -> bool {
        let text = saved_text(&self.config, &self.config_text).and_then(|text| schematic::tidy(&text));
        let read = text.and_then(|text| schematic::nodes(&text).map(|nodes| (text, nodes)));
        match read {
            Ok((text, nodes)) if !nodes.is_empty() => {
                self.drawing = Some(Drawing {
                    lacks: schematic::lacks(&nodes),
                    text,
                    nodes,
                    selected: None,
                    refused: None,
                    at: self.config.clone(),
                    undone: Vec::new(),
                    redone: Vec::new(),
                });
            }
            Ok(_) => self.say(("schematic-none", String::new())),
            Err(message) => self.say(message),
        }
        false
    }

    /// Reads the text drawn, and where it is a machine puts it in place of the one shown. A box that only `moved` changes
    /// the text alone.
    fn take_drawing(&mut self, d: &mut Drawing, moved: bool) -> bool {
        match schematic::nodes(&d.text) {
            Ok(nodes) => (d.lacks, d.nodes) = (schematic::lacks(&nodes), nodes),
            Err(e) => {
                d.refused = Some((None, e));
                return false;
            }
        }
        d.selected = d.selected.take().filter(|id| d.nodes.iter().any(|n| n.id == *id));
        let opened = sim_machines::load_text(&d.text, self.entry.id).and_then(|entry| {
            sim_components::catalog::resolve(entry, &entry.config())?;
            if moved && d.refused.is_none() {
                return Ok((entry.config(), None));
            }
            let fresh = Self::with_config(entry, self.lang, entry.config(), d.text.clone())?;
            Ok((entry.config(), Some(fresh)))
        });
        match opened {
            Ok((config, fresh)) => {
                d.refused = None;
                d.at = config.clone();
                let Some(fresh) = fresh else {
                    (self.config, self.config_text) = (config, d.text.clone());
                    return false;
                };
                // Still the file it was, and not saved: only the machine in it is another.
                let (clean, file, named) =
                    (self.clean.clone(), self.file.clone(), std::mem::take(&mut self.inputs.config_file));
                self.restart(fresh);
                (self.clean, self.file, self.inputs.config_file) = (clean, file, named);
                true
            }
            Err(e) => {
                let node = schematic::node_of(&d.nodes, e.detail());
                d.refused = Some((node, (e.key(), e.detail().to_string())));
                false
            }
        }
    }
}

/// `text` with one edit made, and the node to show after it.
fn changed(text: &str, edit: &Draw, selected: &mut Option<String>) -> Result<String, Reason> {
    match edit {
        Draw::Field(id, field, value) => schematic::set_field(text, id, field, value.as_deref()),
        Draw::Path(path, value) => schematic::set_path(text, path, value),
        Draw::Part(motor, key, article) => {
            let name = Value::from(article.clone()).to_string();
            schematic::set_key(text, &format!("parts.{motor}"), key, (!article.is_empty()).then_some(name.as_str()))
        }
        Draw::Move(id, [x, y]) => {
            schematic::set_field(text, id, "pos", Some(&format!("[{}, {}]", x.round() as i64, y.round() as i64)))
        }
        Draw::Add(list) => {
            let donors: Vec<&str> = FAMILIES.iter().map(|f| f.template()).collect();
            let (text, id) = schematic::add(text, list, &donors)?;
            *selected = Some(id);
            Ok(text)
        }
        Draw::Remove(ids) => schematic::remove(text, ids),
        Draw::RemoveAxis(axis) => schematic::remove(text, &schematic::members(&schematic::nodes(text)?, axis)?),
        Draw::Rename(id, new) => {
            let text = schematic::rename(text, id, new)?;
            *selected = Some(new.clone());
            Ok(text)
        }
        Draw::Insert(assembly, carrier, upright) => {
            let (text, axis) = schematic::insert(text, assembly, carrier.as_deref(), *upright)?;
            *selected = Some(axis);
            Ok(text)
        }
        Draw::Open | Draw::Close | Draw::Select(_) | Draw::Undo | Draw::Redo => Ok(text.to_string()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn portal() -> Model {
        let file = concat!(env!("CARGO_MANIFEST_DIR"), "/../../machines/xyz-portal.toml");
        let mut model = Model::new(MACHINES[0], "en");
        model.open_config(file);
        model
    }

    /// A value changed in the parameter panel goes into the text drawn; a text that is no machine leaves the one shown;
    /// taken back it is the machine again; what was drawn is not saved; a box moved leaves the run going.
    #[test]
    fn a_half_drawn_machine_leaves_the_last_whole_one_running() {
        let mut model = portal();
        assert!(!model.draw(Draw::Open) && model.drawing.is_some());
        model.set_value("mass.carriage_kg = 6.5");
        assert!(!model.draw(Draw::Move("mx".into(), [7.0, 9.0])));
        let text = model.drawing.as_ref().unwrap().text.clone();
        assert!(text.contains("carriage_kg = 6.5") && text.contains("pos = [7, 9]"), "both are in the text");
        let was = model.entry;

        assert!(!model.draw(Draw::Field("gearbox_x".into(), "motor", Some("\"nobody\"".into()))));
        let drawing = model.drawing.as_ref().unwrap();
        assert!(drawing.refused.is_some() && drawing.can_undo());
        assert!(std::ptr::eq(model.entry, was), "the last whole machine stays");
        assert!(model.draw(Draw::Undo), "whole again");
        assert_eq!(model.drawing.as_ref().unwrap().refused, None);
        assert!(model.dirty());
        assert_eq!(model.config.f64("mass.carriage_kg").unwrap(), 6.5);

        assert!(model.draw(Draw::RemoveAxis("z".into())), "{:?}", model.drawing.as_ref().unwrap().refused);
        assert_eq!(model.session.motors.len(), 2);
        assert!(model.draw(Draw::Undo) && model.draw(Draw::Redo));
        assert_eq!(model.session.motors.len(), 2);
    }

    /// Every axis of the kit goes on the belt axis's carriage and makes a machine, level or standing up.
    #[test]
    fn every_axis_of_the_kit_goes_on_a_carriage() {
        for (key, text, axis) in AXES {
            for upright in [false, true] {
                let mut model = Model::new(MACHINES[0], "en");
                assert!(model.new_machine(&NewMachine::new(0)));
                model.draw(Draw::Open);
                let assembly = schematic::assembly(text, axis).unwrap();
                assert!(
                    model.draw(Draw::Insert(assembly, Some("carriage".into()), upright)),
                    "{key} {upright}: {:?} {:?}",
                    model.drawing.as_ref().unwrap().refused,
                    model.messages
                );
                assert_eq!(model.session.motors.len(), 2, "{key}");
            }
        }
    }

    /// Every kind of node and every field of one has its words in both languages, and so has what a machine can lack.
    #[test]
    fn every_node_and_field_has_its_words() {
        for lang in ["en", "de"] {
            let mut model = Model::new(MACHINES[0], lang);
            assert!(model.new_machine(&NewMachine::new(0)));
            for (list, _, fields) in sim_netlist::netlist::NODES {
                assert!(model.tr.has(&format!("node-{list}")), "{lang}: {list}");
                for f in fields.iter().filter(|f| f.name != "pos") {
                    let known = ["node-field", "param"].iter().any(|k| model.tr.has(&format!("{k}-{}", f.name)));
                    assert!(known, "{lang}: {list}.{}", f.name);
                }
            }
        }
    }
}
