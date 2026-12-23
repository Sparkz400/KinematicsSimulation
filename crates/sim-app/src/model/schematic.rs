//! The machine shown as a schematic being edited (`crate::schematic` has the changes). The text drawn may be half built:
//! the machine shown runs on as it was, the parser's error stands at its node, and as soon as the text is a machine
//! again it takes the place of the one shown, not yet saved.

use super::*;
use crate::schematic::{self, Reason};

/// How many changes the schematic takes back.
const STEPS: usize = 100;

/// A pulled stroke goes by whole centimetres, and takes a length that means something within half of one, m.
const GRID_M: f64 = 0.01;
const SNAP_M: f64 = 0.005;

/// The end of a straight axis's travel in the scene, to pull its stroke by.
#[derive(Debug, Clone, PartialEq)]
pub struct Handle {
    pub axis: &'static str,
    pub stroke: f64,
    /// The travel's ends, at 0 and at the stroke.
    pub from: [f64; 3],
    pub to: [f64; 3],
}

impl Handle {
    /// Where the travel ends with `stroke`.
    pub fn end(&self, stroke: f64) -> [f64; 3] {
        std::array::from_fn(|k| self.from[k] + (self.to[k] - self.from[k]) * stroke / self.stroke)
    }
}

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
    /// Whether the boxes and lines are shown; else the machine is built on in the 3D view alone.
    pub canvas: bool,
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
    /// Opens it with its boxes and lines, or (`false`) to build on the machine in the 3D view.
    Open(bool),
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
    /// An axis's stroke pulled to a length, m, with what hangs on it by the machine's laws of size.
    Stroke(String, f64),
    /// An assembly's text on a body (on the frame where `None`), standing up or level.
    Insert(String, Option<String>, bool),
}

impl Model {
    /// The schematic's change. Where it makes another machine, that is opened (`Opened::Drawing`):
    /// whether it is shown already.
    pub fn draw(&mut self, what: Draw) -> bool {
        match what {
            Draw::Open(canvas) => {
                match &mut self.drawing {
                    Some(d) => d.canvas = canvas,
                    None => self.open_drawing(canvas),
                }
                return false;
            }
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
            ref edit => match edit {
                Draw::Stroke(axis, value) => self.stroked(&text, &d.nodes, axis, *value),
                _ => changed(&text, edit, &mut selected),
            }
            .inspect(|new| {
                if *new != text {
                    d.undone.push(text.clone());
                    d.redone.clear();
                    if d.undone.len() > STEPS {
                        d.undone.remove(0);
                    }
                }
            }),
        };
        match next {
            Ok(new) => {
                (d.text, d.selected) = (new, selected);
                self.drawing = Some(d);
                self.take_drawing(moved)
            }
            Err(message) => {
                d.text = text;
                self.drawing = Some(d);
                self.say(message);
                false
            }
        }
    }

    /// Opens the schematic of the machine shown: a machine file's. A machine of a crate has none.
    fn open_drawing(&mut self, canvas: bool) {
        let text = saved_text(&self.config, &self.config_text).and_then(|text| schematic::tidy(&text));
        let read = text.and_then(|text| schematic::nodes(&text).map(|nodes| (text, nodes)));
        match read {
            Ok((text, nodes)) if !nodes.is_empty() => {
                self.drawing = Some(Drawing {
                    lacks: schematic::lacks(&nodes),
                    text,
                    nodes,
                    canvas,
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
    }

    /// Opens the schematic with `text` drawn: a draft's, whether it is a whole machine or not.
    pub(super) fn redraw(&mut self, text: String) {
        self.open_drawing(true);
        let Some(d) = &mut self.drawing else { return };
        if d.text != text {
            d.undone.push(std::mem::replace(&mut d.text, text));
            self.take_drawing(false);
        }
    }

    /// The body drawn as the `nth` part `id` of the scene (`Machine::scene` draws a carriage for each in turn).
    pub fn body_of(&self, (id, nth): (&str, usize)) -> Option<String> {
        let bodies = self.config.array("machine.body").ok().filter(|_| id == "carriage")?;
        bodies.get(nth)?.get("id")?.as_str().map(str::to_string)
    }

    /// The straight axes whose stroke can be pulled in the view while the machine is drawn whole: each with its travel
    /// line's ends in the scene.
    pub fn stroke_handles(&self) -> Vec<Handle> {
        let Some(d) = self.drawing.as_ref().filter(|d| d.refused.is_none()) else { return Vec::new() };
        let of = |(i, line): &(usize, Vec<[f64; 3]>)| {
            let axis = &self.session.axes[*i];
            let node = d.nodes.iter().find(|n| n.list == "axis" && n.id == axis.id)?;
            node.values.contains_key("stroke_m").then(|| Handle {
                axis: axis.id,
                stroke: axis.max - axis.min,
                from: line[0],
                to: line[line.len() - 1],
            })
        };
        self.session.travel.iter().filter_map(of).collect()
    }

    /// The stroke `handle` has pulled to where the ray passes its line, m. It stays within the dimension's range and holds
    /// every target of the cycle, and snaps to the farthest of them, to the other axes' strokes and to whole centimetres.
    pub fn pulled(&self, handle: &Handle, origin: [f64; 3], direction: [f64; 3]) -> f64 {
        let along: [f64; 3] = std::array::from_fn(|k| (handle.to[k] - handle.from[k]) / handle.stroke);
        let apart: [f64; 3] = std::array::from_fn(|k| origin[k] - handle.from[k]);
        let dot = |a: [f64; 3], b: [f64; 3]| (0..3).map(|k| a[k] * b[k]).sum::<f64>();
        let (uu, ur, rr) = (dot(along, along), dot(along, direction), dot(direction, direction));
        let flat = uu * rr - ur * ur;
        // Seen along the axis itself a pull says nothing.
        if flat < 1e-4 * uu * rr {
            return handle.stroke;
        }
        let wanted = (dot(apart, along) * rr - dot(apart, direction) * ur) / flat;
        let farthest = self.farthest(handle.axis);
        let others = self.session.axes.iter().filter(|a| a.unit == "m" && a.id != handle.axis).map(|a| a.max - a.min);
        let near = others.chain([farthest]).filter(|s| (s - wanted).abs() < SNAP_M);
        let snapped = near.min_by(|a, b| (a - wanted).abs().total_cmp(&(b - wanted).abs()));
        let value = snapped.unwrap_or_else(|| (wanted / GRID_M).round() * GRID_M);
        let (least, most) = self.stroke_range(handle.axis);
        value.max(farthest).min(most).max(least)
    }

    /// The farthest place of the cycle and of the start on an axis, m.
    fn farthest(&self, axis: &str) -> f64 {
        let Some(k) = self.session.axes.iter().position(|a| a.id == axis) else { return 0.0 };
        let start = self.config.f64s("start.pose").unwrap_or_default();
        self.waypoints().iter().chain([&start]).filter_map(|p| p.get(k).copied()).fold(0.0, f64::max)
    }

    /// The path of an axis's stroke, where the file names one for it.
    fn stroke_path(&self, axis: &str) -> Option<String> {
        let axes = self.config.array("machine.axis").ok()?;
        let node = axes.iter().find(|a| a.get("id").and_then(Value::as_str) == Some(axis))?;
        node.get("stroke_m")?.as_str().map(str::to_string)
    }

    fn stroke_range(&self, axis: &str) -> (f64, f64) {
        let path = self.stroke_path(axis);
        let dimensions = sim_components::design::dimensions(self.entry);
        let known = dimensions.iter().find(|d| Some(&d.key) == path.as_ref());
        known.map_or((GRID_M, f64::INFINITY), |d| (d.min, d.max))
    }

    /// `text` with an axis's stroke at `value`: by the machine's laws of size where it is one of its dimensions.
    fn stroked(&self, text: &str, nodes: &[schematic::Node], axis: &str, value: f64) -> Result<String, Reason> {
        let number = Value::from(value).to_string();
        let Some(path) = self.stroke_path(axis).filter(|_| nodes.iter().any(|n| n.id == axis)) else {
            return schematic::set_field(text, axis, "stroke_m", Some(&number));
        };
        if !sim_components::design::dimensions(self.entry).iter().any(|d| d.key == path) {
            return schematic::set_path(text, &path, &number);
        }
        let sized = sim_components::design::resize(self.entry, &self.config, &[(path, value)])
            .map_err(|e| (e.key(), e.detail().to_string()))?;
        let mut out = text.to_string();
        for (path, value) in sized.leaves() {
            if !path.starts_with("machine.") && self.config.get(&path).ok() != Some(&value) {
                out = schematic::set_path(&out, &path, &value.to_string())?;
            }
        }
        Ok(out)
    }

    /// Reads the text drawn, and where it is a machine puts it in place of the one shown. A box that only `moved` changes
    /// the text alone.
    fn take_drawing(&mut self, moved: bool) -> bool {
        let Some(d) = &mut self.drawing else { return false };
        match schematic::nodes(&d.text) {
            Ok(nodes) => (d.lacks, d.nodes) = (schematic::lacks(&nodes), nodes),
            Err(e) => {
                d.refused = Some((None, e));
                return false;
            }
        }
        d.selected = d.selected.take().filter(|id| d.nodes.iter().any(|n| n.id == *id));
        // A machine still on its way from the change before is in this text too.
        let waiting = self.opening.as_ref().is_some_and(|o| o.kind == Opened::Drawing);
        let only_text = moved && d.refused.is_none() && !waiting;
        let (id, lang, text) = (self.entry.id, self.lang, d.text.clone());
        let (old_entry, old_config) = (self.entry, self.config.clone());
        let work = move || {
            let opened = sim_machines::load_text(&text, id).and_then(|entry| {
                sim_components::catalog::resolve(entry, &entry.config())?;
                let fresh = (!only_text).then(|| Self::with_config(entry, lang, entry.config(), text.clone()));
                Ok((entry.config(), text, fresh.transpose()?))
            });
            // What is refused is the drawing's to say, by its node.
            let amplitude = default_sweep_amplitude(old_entry, &old_config).ok();
            Ok(opened.map(|(config, text, fresh)| (config, text, fresh.map(|fresh| (fresh, amplitude)))))
        };
        self.open(Opened::Drawing, work, |model, opened| {
            let mut drawing = model.drawing.take();
            let (config, text, fresh) = match opened {
                Ok(Ok(opened)) => opened,
                refused => {
                    if let Some(d) = &mut drawing {
                        let node = match &refused {
                            Ok(Err(e)) => schematic::node_of(&d.nodes, e.detail()),
                            _ => None,
                        };
                        let message = match refused {
                            Err(message) => message,
                            Ok(refused) => refused.err().map(refusal).unwrap_or_default(),
                        };
                        d.refused = Some((node, message));
                    }
                    model.drawing = drawing;
                    return false;
                }
            };
            if let Some(d) = &mut drawing {
                (d.refused, d.at) = (None, config.clone());
            }
            let Some((fresh, amplitude)) = fresh else {
                model.config.replace(config);
                (model.config_text, model.drawing) = (text, drawing);
                return false;
            };
            // Still the file it was, and not saved: only the machine in it is another.
            let (clean, file, named) =
                (model.clean.clone(), model.file.clone(), std::mem::take(&mut model.inputs.config_file));
            let left = model.restart(fresh, amplitude);
            std::thread::spawn(move || drop(left));
            (model.clean, model.file, model.inputs.config_file, model.drawing) = (clean, file, named, drawing);
            true
        })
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
        Draw::Open(_) | Draw::Close | Draw::Select(_) | Draw::Stroke(..) | Draw::Undo | Draw::Redo => {
            Ok(text.to_string())
        }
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
        assert!(!model.draw(Draw::Open(true)) && model.drawing.is_some());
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
                model.draw(Draw::Open(true));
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

    /// A stroke pulled in the view: where the ray passes the travel's line, by whole centimetres, no shorter than the
    /// cycle, equal to another axis's near it; the belt and all else that hangs on it follow by the laws of size.
    #[test]
    fn a_stroke_is_pulled_in_the_view() {
        let mut model = portal();
        assert!(model.stroke_handles().is_empty(), "only while it is built on");
        model.draw(Draw::Open(false));
        let handles = model.stroke_handles();
        assert_eq!(handles.iter().map(|h| h.axis).collect::<Vec<_>>(), ["x", "y", "z"]);
        let x = &handles[0];
        assert_eq!(x.end(x.stroke), x.to);
        // Looked at from the front, 1 m away, and slanted: the ray through a point of the line finds it.
        let look = |to: f64, from: [f64; 3]| {
            let at = x.end(to);
            model.pulled(x, from, std::array::from_fn(|k| at[k] - from[k]))
        };
        for from in [[0.3, -3.0, 0.4], [2.0, -1.0, 2.5]] {
            assert!((look(1.4321, from) - 1.43).abs() < 1e-9, "{}", look(1.4321, from));
            assert!((look(9.0, from) - 3.0).abs() < 1e-9, "the dimension's range");
            assert!((look(0.01, from) - model.farthest("x")).abs() < 1e-9, "the cycle stays on the axis");
        }
        let z = &handles[2];
        assert_eq!(model.pulled(z, z.end(0.0), [0.0, 0.0, 1.0]), z.stroke, "looked at along the axis");

        let (belt, was) = (model.config.f64("geometry.belt_x_m").unwrap(), x.stroke);
        assert!(model.draw(Draw::Stroke("x".into(), 1.5 * was)), "{:?}", model.messages);
        assert!((model.stroke_handles()[0].stroke - 1.5 * was).abs() < 1e-9);
        let share = 0.869565217391;
        let grown = belt * (1.0 - share + share * 1.5);
        assert!((model.config.f64("geometry.belt_x_m").unwrap() - grown).abs() < 1e-9, "the belt grew with it");
        assert!(model.draw(Draw::Undo));
        assert_eq!(model.config.f64("geometry.belt_x_m").unwrap(), belt, "one step back");
        assert_eq!(model.body_of(("carriage", 1)).as_deref(), Some("y_carriage"));
        assert_eq!(model.body_of(("beam", 0)), None);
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
