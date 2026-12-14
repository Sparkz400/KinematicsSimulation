//! The guided "New machine" dialog's logic: a family's machine file from `machines/` as the template, the main
//! values the user typed put into it, the parts picked named in its `[parts]`, and the machine opened from that text
//! as a machine file is opened (`Model::open_config`). Every value the dialog does not ask stays the template's.

use super::*;

/// One value the dialog asks: its config path, the range it accepts (in the path's unit) and the coordinates of the
/// start pose and every cycle target it scales (by the typed value over the template's), so that a longer stroke moves
/// the cycle out with it. `also`: paths set to the same value (a delta's speed limit holds for x, y and z alike).
pub struct Field {
    pub path: &'static str,
    pub low: f64,
    pub high: f64,
    pub pose: &'static [usize],
    pub also: &'static [&'static str],
}

const fn field(path: &'static str, low: f64, high: f64) -> Field {
    Field { path, low, high, pose: &[], also: &[] }
}

/// A family of machines: its label key, its template (a machine file of `machines/`), the values asked, and whether it
/// has a belt (a belt and a belt axis to pick).
pub struct Family {
    pub key: &'static str,
    pub template: &'static str,
    pub fields: &'static [Field],
    pub belt: bool,
}

/// The families the dialog offers. shortcut: no screw-driven axis of its own, as machines/ has no such file to start from;
/// add one there and a line here.
pub const FAMILIES: [Family; 3] = [
    Family {
        key: "ui-new-family-axis",
        template: include_str!("../../../../machines/single-axis.toml"),
        fields: &[
            Field { pose: &[0], ..field("geometry.stroke_m", 0.05, 6.0) },
            field("geometry.incline_deg", 0.0, 90.0),
            field("mass.carriage_kg", 0.1, 200.0),
            field("mass.payload_kg", 0.0, 200.0),
            field("axis.x.max_velocity_m_s", 0.01, 10.0),
            field("axis.x.max_acceleration_m_s2", 0.1, 200.0),
        ],
        belt: true,
    },
    Family {
        key: "ui-new-family-gantry",
        template: include_str!("../../../../machines/t-gantry.toml"),
        fields: &[
            Field { pose: &[0], ..field("geometry.stroke_x_m", 0.1, 6.0) },
            Field { pose: &[1], ..field("geometry.stroke_z_m", 0.05, 2.0) },
            field("mass.carriage_kg", 0.1, 200.0),
            field("mass.z_axis_kg", 0.1, 100.0),
            field("mass.payload_kg", 0.0, 100.0),
            field("axis.x.max_velocity_m_s", 0.01, 10.0),
            field("axis.x.max_acceleration_m_s2", 0.1, 200.0),
            field("axis.z.max_velocity_m_s", 0.01, 10.0),
            field("axis.z.max_acceleration_m_s2", 0.1, 200.0),
        ],
        belt: true,
    },
    Family {
        key: "ui-new-family-delta",
        template: include_str!("../../../../machines/delta-d3.toml"),
        fields: &[
            field("geometry.base_radius_m", 0.05, 1.0),
            field("geometry.platform_radius_m", 0.01, 0.5),
            field("geometry.upper_arm_m", 0.1, 1.5),
            // shortcut: the cycle scales with the forearm alone, a guess at the workspace; edit the targets after.
            Field { pose: &[0, 1, 2], ..field("geometry.forearm_m", 0.2, 3.0) },
            field("mass.platform_kg", 0.1, 20.0),
            field("mass.payload_kg", 0.0, 20.0),
            Field {
                also: &["axis.y.max_velocity_m_s", "axis.z.max_velocity_m_s"],
                ..field("axis.x.max_velocity_m_s", 0.01, 20.0)
            },
            Field {
                also: &["axis.y.max_acceleration_m_s2", "axis.z.max_acceleration_m_s2"],
                ..field("axis.x.max_acceleration_m_s2", 0.1, 500.0)
            },
        ],
        belt: false,
    },
];

/// What the dialog holds while it is open: the family picked, the text of every field (in the order of its `fields`),
/// the machine's name, and the parts as the config file row names them (motor, supply, gearbox, drive, belt, axis; ""
/// keeps the template's).
#[derive(Clone, Debug, PartialEq)]
pub struct NewMachine {
    pub family: usize,
    pub values: Vec<String>,
    pub name: String,
    pub parts: [String; 6],
}

impl NewMachine {
    /// The family's fields filled with its template's values.
    pub fn new(family: usize) -> Self {
        let template = Config::parse(FAMILIES[family].template).expect("a shipped machine file parses");
        let values =
            FAMILIES[family].fields.iter().map(|f| template.f64(f.path).map_or(String::new(), short)).collect();
        let parts = std::array::from_fn(|i| if i == 1 { "400v".to_string() } else { String::new() });
        Self { family, values, name: String::new(), parts }
    }

    /// Each field's value, or the field's index where its text is no number in its range.
    pub fn numbers(&self) -> Result<Vec<f64>, usize> {
        let fields = FAMILIES[self.family].fields;
        let read = |(i, (f, text)): (usize, (&Field, &String))| {
            text.trim().parse::<f64>().ok().filter(|v| (f.low..=f.high).contains(v)).ok_or(i)
        };
        fields.iter().zip(&self.values).enumerate().map(read).collect()
    }

    /// The machine file's text: the template's with the typed values (their comments kept), the cycle and start pose
    /// scaled with them, the parts named, an id and a name, and a header that says what was typed and what not.
    pub fn text(&self) -> Result<String, usize> {
        let family = &FAMILIES[self.family];
        let numbers = self.numbers()?;
        let template = Config::parse(family.template).expect("a shipped machine file parses");
        let mut doc: toml_edit::DocumentMut = family.template.parse().expect("a shipped machine file parses");
        let mut scale = Vec::new();
        for (f, &v) in family.fields.iter().zip(&numbers) {
            for path in std::iter::once(&f.path).chain(f.also) {
                set_kept(&mut doc, path, toml_edit::Value::from(v));
            }
            let was = template.f64(f.path).unwrap_or(v);
            scale.extend(f.pose.iter().map(|&k| (k, if was != 0.0 { v / was } else { 1.0 })));
        }
        let scaled = |pose: &mut toml_edit::Array| {
            for &(k, by) in &scale {
                if let Some(x) = pose.get(k).and_then(|x| x.as_float()) {
                    pose.replace(k, x * by);
                }
            }
        };
        if let Some(pose) = doc["start"]["pose"].as_array_mut() {
            scaled(pose);
        }
        if let Some(segments) = doc["cycle"]["segment"].as_array_of_tables_mut() {
            for target in segments.iter_mut().filter_map(|s| s["target"].as_array_mut()) {
                scaled(target);
            }
        }
        const PARTS_KEYS: [&str; 6] = ["motor", "motor_supply", "gearbox", "drive", "belt", "axis"];
        for (key, name) in PARTS_KEYS.iter().zip(&self.parts) {
            set_kept(&mut doc, &format!("parts.{key}"), toml_edit::Value::from(name.trim()));
        }
        let name = if self.name.trim().is_empty() { "New machine" } else { self.name.trim() };
        set_kept(&mut doc, "machine.id", toml_edit::Value::from(self.id()));
        set_kept(&mut doc, "machine.name", toml_edit::Value::from(name));
        let typed: Vec<String> =
            family.fields.iter().zip(&numbers).map(|(f, v)| format!("#   {} = {v}", f.path)).collect();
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
             # Every other value is the template's (this family's file in machines/): [estimate] unless its comment says\n\
             # [catalogue], and a named part's catalogue values replace its numbers when the file is loaded.\n{body}",
            [typed, parts].concat().join("\n"),
        ))
    }

    /// The machine's id: the family's, as "new-<family>".
    pub fn id(&self) -> String {
        format!("new-{}", FAMILIES[self.family].key.trim_start_matches("ui-new-family-"))
    }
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
        format!("{} ({} \u{2026} {})", self.param_label(f.path), f.low, f.high)
    }

    /// Makes the machine the dialog describes and opens it in place of the one shown, not yet in a file: Save asks
    /// where. A value out of its range, a part the catalogue does not have, or a machine the file does not build is
    /// reported, and the machine shown stays. True where it opened.
    pub fn new_machine(&mut self, form: &NewMachine) -> bool {
        let fields = FAMILIES[form.family].fields;
        let text = match form.text() {
            Ok(text) => text,
            Err(i) => {
                let message = ("ui-new-out-of-range", self.new_machine_label(&fields[i]));
                self.say(message);
                return false;
            }
        };
        let opened = sim_machines::load_text(&text, &form.id()).and_then(|entry| {
            sim_components::catalog::resolve(entry, &entry.config())?;
            Self::with_config(entry, self.lang, entry.config(), text)
        });
        match opened {
            Ok(fresh) => {
                self.restart(fresh);
                self.inputs.config_file = String::new();
                self.file = String::new();
                self.say(("ui-new-opened", form.id()));
                true
            }
            Err(e) => {
                self.say((e.key(), e.detail().to_string()));
                false
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_family_builds_from_its_template_and_scales_its_cycle_with_the_stroke() {
        for family in 0..FAMILIES.len() {
            let form = NewMachine::new(family);
            let text = form.text().expect("the template's values are in range");
            let entry = sim_machines::load_text(&text, &form.id()).expect("the template builds");
            sim_components::catalog::resolve(entry, &entry.config()).expect("no part named");
        }
        // The axis: stroke 1 m to 2 m moves the cycle's far target from 0.9 m to 1.8 m.
        let mut form = NewMachine::new(0);
        form.values[0] = "2".into();
        let motor = "1FK2205-4AF";
        form.parts[0] = motor.into();
        let config = Config::parse(&form.text().unwrap()).unwrap();
        assert_eq!(config.f64("geometry.stroke_m").unwrap(), 2.0);
        let far = config.array("cycle.segment").unwrap()[0].get("target").unwrap().as_array().unwrap()[0].as_float();
        assert!((far.unwrap() - 1.8).abs() < 1e-12, "{far:?}");
        assert_eq!(config.get("parts.motor").unwrap().as_str(), Some(motor));
        // A value out of its range names its field.
        form.values[2] = "-1".into();
        assert_eq!(form.text(), Err(2));
    }
}
