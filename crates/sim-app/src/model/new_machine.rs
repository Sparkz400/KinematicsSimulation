//! The guided "New machine" dialog's logic: a machine file from `machines/` as the template, the values the user typed
//! put into it, the parts picked named in its `[parts]`, and the machine opened from that text as a machine file is
//! opened (`Model::open_config`). The dimensions asked are the template's own (`[design]`), so that what hangs on them
//! follows. Every value the dialog does not ask stays the template's.

use super::*;
use sim_components::analysis::on_window;
use sim_components::design::{dimensions, retuned_for, sized};
use std::sync::OnceLock;
use std::sync::atomic::AtomicBool;
use std::sync::atomic::Ordering::Relaxed;

/// One value the dialog asks: its config path, the range it accepts (in the path's unit), and whether it is a dimension
/// of the template (what hangs on it follows). `also`: paths set to the same value (a delta's speed limit holds for x, y
/// and z alike).
pub struct Field {
    pub path: String,
    pub low: f64,
    pub high: f64,
    pub dimension: bool,
    pub also: Vec<String>,
}

/// A family of machines: its label key and its template, a machine file of `machines/`.
pub struct Family {
    pub key: &'static str,
    template: &'static str,
    read: OnceLock<Template>,
    asked: AtomicBool,
}

struct Template {
    entry: &'static MachineEntry,
    config: Config,
    fields: Vec<Field>,
    belt: bool,
}

const fn family(key: &'static str, template: &'static str) -> Family {
    Family { key, template, read: OnceLock::new(), asked: AtomicBool::new(false) }
}

/// The families the dialog offers: every machine file of `machines/`.
pub static FAMILIES: [Family; 22] = [
    family("ui-new-family-axis", include_str!("../../../../machines/single-axis.toml")),
    family("ui-new-family-gantry", include_str!("../../../../machines/t-gantry.toml")),
    family("ui-new-family-delta", include_str!("../../../../machines/delta-d3.toml")),
    family("ui-new-family-portal", include_str!("../../../../machines/xyz-portal.toml")),
    family("ui-new-family-gripper-portal", include_str!("../../../../machines/gripper-portal.toml")),
    family("ui-new-family-screw-portal", include_str!("../../../../machines/screw-portal.toml")),
    family("ui-new-family-rack-gantry", include_str!("../../../../machines/rack-gantry.toml")),
    family("ui-new-family-dual-gantry", include_str!("../../../../machines/dual-gantry.toml")),
    family("ui-new-family-corexy", include_str!("../../../../machines/corexy.toml")),
    family("ui-new-family-h-bot", include_str!("../../../../machines/h-bot.toml")),
    family("ui-new-family-portal-c", include_str!("../../../../machines/portal-c.toml")),
    family("ui-new-family-five-axis", include_str!("../../../../machines/five-axis.toml")),
    family("ui-new-family-five-axis-table", include_str!("../../../../machines/five-axis-table.toml")),
    family("ui-new-family-planar-delta", include_str!("../../../../machines/planar-delta.toml")),
    family("ui-new-family-lift", include_str!("../../../../machines/induction-lift.toml")),
    family("ui-new-family-scissor", include_str!("../../../../machines/scissor-lift.toml")),
    family("ui-new-family-stepper", include_str!("../../../../machines/stepper-axis.toml")),
    family("ui-new-family-stepper-servo", include_str!("../../../../machines/stepper-servo-axis.toml")),
    family("ui-new-family-pneumatic", include_str!("../../../../machines/pneumatic-axis.toml")),
    family("ui-new-family-servo-pneumatic", include_str!("../../../../machines/servo-pneumatic-axis.toml")),
    family("ui-new-family-hydraulic", include_str!("../../../../machines/hydraulic-axis.toml")),
    family("ui-new-family-scara", include_str!("../../../../machines/scara.toml")),
];

/// Three digits, for a range nobody has chosen.
fn about(v: f64) -> f64 {
    format!("{v:.2e}").parse().unwrap_or(v)
}

impl Family {
    fn read(&self) -> &Template {
        self.read.get_or_init(|| {
            let entry = sim_machines::load_text(self.template, "new").expect("a shipped machine file loads");
            let config = entry.config();
            let mut fields = Vec::new();
            let mut follows = Vec::new();
            for d in dimensions(entry) {
                follows.extend(d.scales.into_iter().map(|s| s.key));
                fields.push(Field { path: d.key, low: d.min, high: d.max, dimension: true, also: Vec::new() });
            }
            let mut ask = |path: String, low: f64, high: f64, also: Vec<String>| {
                fields.push(Field { path, low, high, dimension: false, also });
            };
            if config.f64("geometry.incline_deg").is_ok() {
                ask("geometry.incline_deg".into(), 0.0, 90.0, Vec::new());
            }
            // The masses no dimension moves.
            for path in config.number_keys() {
                let table = path.split('.').next().unwrap_or_default();
                if ["mass", "lift"].contains(&table) && path.ends_with("_kg") && !follows.contains(&path) {
                    let now = config.f64(&path).unwrap_or_default();
                    let low = if path.ends_with(".payload_kg") { 0.0 } else { about(now / 50.0) };
                    ask(path, low, about(now * 50.0), Vec::new());
                }
            }
            // A linkage's axes share their motors, and so one limit.
            let shared = config.get("machine.linkage").is_ok();
            let machine = (entry.build)(&config).expect("a shipped machine file builds");
            let axes: Vec<&str> = machine.axes().iter().map(|a| a.id).collect();
            for &axis in if shared { &axes[..1] } else { &axes[..] } {
                for leaf in ["max_velocity", "max_acceleration"] {
                    let unit = |axis: &str| {
                        let of = if leaf == "max_velocity" { ["m_s", "rad_s"] } else { ["m_s2", "rad_s2"] };
                        let paths = of.map(|u| format!("axis.{axis}.{leaf}_{u}"));
                        paths.into_iter().find(|p| config.f64(p).is_ok())
                    };
                    let Some(path) = unit(axis) else { continue };
                    let now = config.f64(&path).unwrap_or_default();
                    let also = if shared { axes[1..].iter().filter_map(|a| unit(a)).collect() } else { Vec::new() };
                    ask(path, about(now / 100.0), about(now * 10.0), also);
                }
            }
            let belt = config.get("machine.section").is_ok();
            Template { entry, config, fields, belt }
        })
    }

    /// Whether its template is read. That builds the machine: where a window waits, the first call has it done in the
    /// background.
    fn ready(&'static self) -> bool {
        if self.read.get().is_none() && on_window() {
            if !self.asked.swap(true, Relaxed) {
                std::thread::spawn(|| {
                    crate::threads::give_way();
                    self.read();
                });
            }
            return false;
        }
        true
    }

    /// The machine file's text.
    pub fn template(&self) -> &'static str {
        self.template
    }

    pub fn fields(&self) -> &[Field] {
        &self.read().fields
    }

    /// Whether it has a belt (a belt and a belt axis to pick).
    pub fn belt(&self) -> bool {
        self.read().belt
    }
}

/// What the dialog holds while it is open: the family picked, the text of every field (in the order of its `fields`),
/// the machine's name, and the parts as the config file row names them (motor, supply, gearbox, drive, belt, axis; ""
/// keeps the template's).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct NewMachine {
    pub family: usize,
    pub values: Vec<String>,
    pub name: String,
    pub parts: [String; 6],
}

/// Why the dialog's values make no machine: a field (its index) that is no number in its range, or what the template's
/// laws of size refuse.
#[derive(Debug, PartialEq)]
pub enum Refused {
    Field(usize),
    Machine(ConfigError),
}

const PARTS_KEYS: [&str; 6] = ["motor", "motor_supply", "gearbox", "drive", "belt", "axis"];

impl NewMachine {
    /// The family's fields filled with its template's values; none while the template is still being read (`fill`).
    pub fn new(family: usize) -> Self {
        if !FAMILIES[family].ready() {
            return Self { family, values: Vec::new(), name: String::new(), parts: Default::default() };
        }
        let template = FAMILIES[family].read();
        let typed = |v| crate::numbers::shown(&plain(v));
        let values =
            template.fields.iter().map(|f| template.config.f64(&f.path).map_or(String::new(), typed)).collect();
        let part = |key| template.config.get(&format!("parts.{key}")).ok().and_then(Value::as_str).unwrap_or_default();
        Self { family, values, name: String::new(), parts: PARTS_KEYS.map(|key| part(key).to_string()) }
    }

    /// Fills in the template's values once they are read: whether they are there.
    pub fn fill(&mut self) -> bool {
        if self.values.is_empty() {
            *self = Self { name: std::mem::take(&mut self.name), ..Self::new(self.family) };
        }
        !self.values.is_empty()
    }

    /// Each field's value, or the field's index where its text is no number in its range.
    pub fn numbers(&self) -> Result<Vec<f64>, usize> {
        let read = |(i, (f, text)): (usize, (&Field, &String))| {
            crate::numbers::typed(text).filter(|v| (f.low..=f.high).contains(v)).ok_or(i)
        };
        FAMILIES[self.family].fields().iter().zip(&self.values).enumerate().map(read).collect()
    }

    /// The machine file's text: the template's with the typed values and what hangs on its dimensions (their comments
    /// kept), the cycle and start pose moved with the working range, the parts named, an id and a name, and a header that
    /// says what was typed and what not.
    pub fn text(&self) -> Result<String, Refused> {
        let numbers = self.numbers().map_err(Refused::Field)?;
        let Template { entry, config, fields, .. } = FAMILIES[self.family].read();
        let typed = || fields.iter().zip(&numbers);
        let sizes: Vec<(String, f64)> =
            typed().filter(|(f, _)| f.dimension).map(|(f, v)| (f.path.clone(), *v)).collect();
        let resized = sized(entry, config, &sizes).and_then(|out| retuned_for(entry, config, out));
        let resized = resized.map_err(Refused::Machine)?;
        let mut doc: toml_edit::DocumentMut =
            FAMILIES[self.family].template.parse().expect("a shipped machine file parses");
        for path in config.number_keys() {
            if let (Ok(was), Ok(now)) = (config.f64(&path), resized.f64(&path))
                && was != now
            {
                set_kept(&mut doc, &path, toml_edit::Value::from(plain(now).parse::<f64>().unwrap_or(now)));
            }
        }
        for (f, &v) in typed().filter(|(f, _)| !f.dimension) {
            for path in std::iter::once(&f.path).chain(&f.also) {
                if config.f64(path) != Ok(v) {
                    set_kept(&mut doc, path, toml_edit::Value::from(v));
                }
            }
        }
        // The start and every target keep their place between the ends of each axis.
        let axes = |cfg: &Config| -> Result<Vec<(f64, f64)>, Refused> {
            let machine = (entry.build)(cfg).map_err(Refused::Machine)?;
            Ok(machine.axes().iter().map(|a| (a.min, a.max)).collect())
        };
        let (before, after) = (axes(config)?, axes(&resized)?);
        let moved = |pose: &mut toml_edit::Array| {
            for (k, ((low, high), (to_low, to_high))) in before.iter().zip(&after).enumerate() {
                let same = (low, high) == (to_low, to_high) || high <= low;
                if let Some(x) = pose.get(k).and_then(|x| x.as_float()).filter(|_| !same) {
                    let at = to_low + (x - low) / (high - low) * (to_high - to_low);
                    pose.replace(k, plain(at).parse::<f64>().unwrap_or(at));
                }
            }
        };
        if let Some(pose) = doc["start"]["pose"].as_array_mut() {
            moved(pose);
        }
        if let Some(segments) = doc["cycle"]["segment"].as_array_of_tables_mut() {
            for target in segments.iter_mut().filter_map(|s| s.get_mut("target")?.as_array_mut()) {
                moved(target);
            }
        }
        for (key, name) in PARTS_KEYS.iter().zip(&self.parts) {
            set_kept(&mut doc, &format!("parts.{key}"), toml_edit::Value::from(name.trim()));
        }
        let name = if self.name.trim().is_empty() { "New machine" } else { self.name.trim() };
        set_kept(&mut doc, "machine.id", toml_edit::Value::from(self.id()));
        set_kept(&mut doc, "machine.name", toml_edit::Value::from(name));
        let typed: Vec<String> = typed().map(|(f, v)| format!("#   {} = {v}", f.path)).collect();
        let parts: Vec<String> = PARTS_KEYS
            .iter()
            .zip(&self.parts)
            .filter(|(_, n)| !n.trim().is_empty())
            .map(|(k, n)| format!("#   parts.{k} = {:?}", n.trim()))
            .collect();
        // The template's own header describes the template.
        let body = doc.to_string();
        let body = &body[body.find("format_version").unwrap_or(0)..];
        Ok(format!(
            "# Written by the app's New machine dialog. Typed in the dialog, with the parts picked from the catalogue:\n\
             {}\n\
             # What hangs on the dimensions follows them by the laws in [design]. Every other value is the template's (this\n\
             # family's file in machines/): [estimate] unless its comment says [catalogue], and a named part's catalogue\n\
             # values replace its numbers when the file is loaded.\n{body}",
            [typed, parts].concat().join("\n"),
        ))
    }

    /// The machine's id: the family's, as "new-<family>".
    pub fn id(&self) -> String {
        format!("new-{}", FAMILIES[self.family].key.trim_start_matches("ui-new-family-"))
    }
}

/// A number as a person writes it: ten digits at most, no trailing zeros.
fn plain(v: f64) -> String {
    format!("{v:.9e}").parse::<f64>().unwrap_or(v).to_string()
}

/// Sets the value at `path`, keeping the comment beside the value it replaces.
fn set_kept(doc: &mut toml_edit::DocumentMut, path: &str, mut value: toml_edit::Value) {
    let mut item = doc.as_item_mut();
    for key in path.split('.') {
        item = &mut item[key];
    }
    if let Some(old) = item.as_value() {
        *value.decor_mut() = old.decor().clone();
    }
    *item = toml_edit::Item::Value(value);
}

impl Model {
    /// The label of a field of the dialog, with its unit and range: "Geometry · Stroke [m] (0.05 … 6)".
    pub fn new_machine_label(&self, f: &Field) -> String {
        format!("{} ({} \u{2026} {})", self.param_label(&f.path), f.low, f.high)
    }

    /// Makes the machine the dialog describes and opens it in place of the one shown, not yet in a file: Save asks
    /// where. A value out of its range, a part the catalogue does not have, or a machine the file does not build is
    /// reported, and the machine shown stays. True where it opened.
    pub fn new_machine(&mut self, form: &NewMachine) -> bool {
        // The field out of its range is named here: its label is the machine's shown.
        let fields = FAMILIES[form.family].fields();
        let labels: Vec<String> = fields.iter().map(|f| self.new_machine_label(f)).collect();
        let (form, lang, id) = (form.clone(), self.lang, form.id());
        let start = move || {
            let text = form.text().map_err(|e| match e {
                Refused::Field(i) => ("ui-new-out-of-range", labels[i].clone()),
                Refused::Machine(e) => refusal(e),
            })?;
            let entry = sim_machines::load_text(&text, &form.id()).map_err(refusal)?;
            sim_components::catalog::resolve(entry, &entry.config()).map_err(refusal)?;
            Self::with_config(entry, lang, entry.config(), text).map_err(refusal)
        };
        self.open_machine(Opened::New, start, |model, _| {
            // Made: the dialog closes.
            model.inputs.new_machine = None;
            model.say(("ui-new-opened", id));
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every family builds as its template has it, and with every dimension halfway to its largest: its start and its cycle
    /// stay in the working range, and it plans its first move.
    #[test]
    fn every_family_builds_in_its_own_and_another_size() {
        for family in 0..FAMILIES.len() {
            let mut form = NewMachine::new(family);
            assert_eq!(form.numbers().map(|n| n.len()), Ok(form.values.len()), "{}", form.id());
            for larger in [false, true] {
                for (f, text) in FAMILIES[family].fields().iter().zip(&mut form.values).filter(|_| larger) {
                    let now: f64 = text.parse().unwrap();
                    if f.dimension && !f.path.ends_with("pulley_radius_m") {
                        *text = plain(now + 0.25 * (f.high - now));
                    }
                }
                let text = form.text().unwrap_or_else(|e| panic!("{} {larger}: {e:?}", form.id()));
                let entry =
                    sim_machines::load_text(&text, &form.id()).unwrap_or_else(|e| panic!("{}: {e:?}", form.id()));
                let cfg = sim_components::catalog::resolve(entry, &entry.config()).unwrap();
                let machine = (entry.build)(&cfg).unwrap();
                let segments = cfg.array("cycle.segment").unwrap();
                let targets = segments.iter().filter_map(|s| s.get("target")?.as_array());
                let start = cfg.f64s("start.pose").unwrap();
                let targets = targets.map(|t| t.iter().map(|x| x.as_float().unwrap()).collect::<Vec<_>>());
                for pose in targets.chain([start]) {
                    assert_eq!(machine.unreachable(&pose, 0.0), None, "{} {larger}: {pose:?}", form.id());
                    for (x, a) in pose.iter().zip(machine.axes()) {
                        assert!((a.min..=a.max).contains(x), "{} {larger}: {} = {x}", form.id(), a.id);
                    }
                }
            }
        }
    }

    /// The belt axis: a stroke of 2 m for 1 m moves the cycle's far target from 0.9 m to 1.8 m, and the belt over the far
    /// idler is 2 m longer, 4.45 m.
    #[test]
    fn a_longer_axis_takes_its_belt_and_its_cycle_along() {
        let mut form = NewMachine::new(0);
        let at = |path: &str| FAMILIES[0].fields().iter().position(|f| f.path == path).unwrap();
        form.values[at("geometry.stroke_m")] = "2".into();
        let motor = "1FK2205-4AF";
        form.parts[0] = motor.into();
        let config = Config::parse(&form.text().unwrap()).unwrap();
        assert_eq!(config.f64("geometry.stroke_m").unwrap(), 2.0);
        assert!((config.f64("geometry.belt_x_m").unwrap() - 4.45).abs() < 1e-9);
        let far = config.array("cycle.segment").unwrap()[0].get("target").unwrap().as_array().unwrap()[0].as_float();
        assert!((far.unwrap() - 1.8).abs() < 1e-9, "{far:?}");
        assert_eq!(config.get("parts.motor").unwrap().as_str(), Some(motor));
        // A value out of its range names its field.
        let mass = at("mass.carriage_kg");
        form.values[mass] = "-1".into();
        assert_eq!(form.text(), Err(Refused::Field(mass)));
    }
}
