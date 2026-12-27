//! The parts list of a machine: what its config names from the catalogue, with how many, from which maker and how heavy.

use super::elements;
use super::mechanics::{
    cylinder_row, cylinder_weight, estimated_axis_data, gearbox_name, guide_set, guide_weight, magnet_track_weight,
    mech_axis_parts, screw_row, screw_weight,
};
use super::{
    Co2, ELEMENTS, Parts, PriceList, Row, axis_data, axis_weight, gearbox_mass, motor_config, motor_mass_for, part_of,
    profile, rows, table, table_names,
};
use sim_core::{Config, ConfigError, MachineEntry};

/// One line of the parts list.
#[derive(Debug, Clone, PartialEq)]
pub struct Part {
    /// "motor", "gearbox", "drive", "axis", "belt", "beam" or one of `ELEMENTS`: what it is, as `[parts]` calls it;
    /// "profile" for the stand's members (`stand`).
    pub kind: &'static str,
    /// The part number, or the name the catalogue has it by (gearbox, axis, belt).
    pub name: String,
    /// How many; of a beam and a stand's profile the metres.
    pub count: f64,
    /// The weight of all of them, kg; `None` where the catalogue has none (drives, a belt, whose length no config has).
    pub mass_kg: Option<f64>,
    /// The table of the catalogue it is in, "siemens/motors_s210.csv"; "" where none has it.
    pub table: &'static str,
    /// The part is of the company's own rows (`use_directories`), not of the catalogue.
    pub own: bool,
    /// What its row does not print and the run takes from an estimate or the config (`estimate-<name>`).
    pub estimated: Vec<&'static str>,
}

impl Part {
    /// The maker, as the catalogue's folder is called.
    pub fn maker(&self) -> &'static str {
        self.table.split_once('/').map_or("", |(maker, _)| maker)
    }

    /// Where its data is from: the table, "(own)" after it for a row of the company's own.
    pub fn source(&self) -> String {
        format!("{}{}", self.table, if self.own { " (own)" } else { "" })
    }
}

impl PriceList {
    /// The price of all pieces of a line; `None` where the list lacks the part.
    pub fn of(&self, part: &Part) -> Option<f64> {
        self.prices.get(&part.name).map(|price| price * part.count)
    }

    /// The CO2 equivalent of all pieces of a line, kg; `None` where the list lacks it, or gives it per kg of a part whose
    /// weight the catalogue does not have.
    pub fn co2_kg(&self, part: &Part) -> Option<f64> {
        match *self.co2.get(&part.name)? {
            Co2::PerPiece(kg) => Some(kg * part.count),
            Co2::PerKg(share) => Some(share * part.mass_kg?),
        }
    }

    /// The price of the whole list, or the parts it lacks.
    pub fn total(&self, list: &[Part]) -> Result<f64, Vec<String>> {
        sum(list, |p| self.of(p))
    }

    /// The CO2 equivalent of the whole list, kg, or the parts without one.
    pub fn co2_total(&self, list: &[Part]) -> Result<f64, Vec<String>> {
        sum(list, |p| self.co2_kg(p))
    }

    /// `co2_total` in words; `None` for a list without a column for it.
    pub fn co2_text(&self, list: &[Part], tr: &sim_core::Translations) -> Option<String> {
        self.has_co2.then(|| match self.co2_total(list) {
            Ok(total) => tr.tr_arg("parts-co2-total", &format!("{total:.1}")),
            Err(missing) => tr.tr_arg("parts-co2-missing", &missing.join(", ")),
        })
    }

    /// `total` in words.
    pub fn total_text(&self, list: &[Part], tr: &sim_core::Translations) -> String {
        match self.total(list) {
            Ok(total) => tr.tr_arg("parts-total", format!("{total:.2} {}", self.currency).trim_end()),
            Err(missing) => tr.tr_arg("parts-unpriced", &missing.join(", ")),
        }
    }
}

/// The sum over the list, or the names of the parts without a value: a missing one never counts as 0.
fn sum(list: &[Part], of: impl Fn(&Part) -> Option<f64>) -> Result<f64, Vec<String>> {
    let missing: Vec<String> = list.iter().filter(|p| of(p).is_none()).map(|p| p.name.clone()).collect();
    if missing.is_empty() { Ok(list.iter().filter_map(of).sum()) } else { Err(missing) }
}

/// Names with how many, each name once, in the order they first come up; "" is no part.
pub(super) fn tally(names: impl IntoIterator<Item = (String, f64)>) -> Vec<(String, f64)> {
    let mut out: Vec<(String, f64)> = Vec::new();
    for (name, n) in names.into_iter().filter(|(name, _)| !name.is_empty()) {
        match out.iter_mut().find(|(known, _)| *known == name) {
            Some((_, count)) => *count += n,
            None => out.push((name, n)),
        }
    }
    out
}

/// The parts `named` names (`[parts]` and each motor's `[parts.<id>]`, before `resolve` empties them): every motor's
/// motor, gearbox, drive, coupling and brake, then the axis, by its screws and guide carriages where it is made of those,
/// the belt and the other machine elements: a pinion per rack, as many pieces of rack as each axis with one needs, a
/// valve per cylinder, the cups of the gripper, a pulley bearing per motor.
/// Empty where the config names none, as the shipped ones with values set by hand. A drive for two axes is listed
/// once per motor, as the search counts it. The weights are the search's: a motor with its brake and a linear motor
/// with its magnet track, guides with both rails, at the strokes of `resolved`, the config the run uses.
pub fn parts_list(entry: &MachineEntry, named: &Config, resolved: &Config) -> Result<Vec<Part>, ConfigError> {
    let shared = Parts::of(named)?;
    let mut lines: Vec<Part> = Vec::new();
    let mut add = |kind: &'static str, name: &str, count: f64, mass_kg: Option<f64>, supply: &str| {
        if name.is_empty() {
            return;
        }
        match lines.iter_mut().find(|p| p.kind == kind && p.name == name) {
            Some(p) => {
                p.count += count;
                p.mass_kg = p.mass_kg.zip(mass_kg).map(|(a, b)| a + b);
            }
            None => {
                let (table, own) = table_of(kind, name, supply);
                let estimated = match kind {
                    "motor" => {
                        let mut out = super::estimated_data(name, supply, "");
                        out.extend(super::brake_unknown(resolved, name, supply).then_some("motor-brake"));
                        out
                    }
                    "drive" => super::estimated_data("", supply, name),
                    "gearbox" => super::estimated_gearbox_data(resolved, name),
                    "axis" => estimated_axis_data(name),
                    _ => elements::estimated_element_data(kind, name),
                };
                lines.push(Part { kind, name: name.into(), count, mass_kg, table, own, estimated });
            }
        }
    };
    let machine = (entry.build)(resolved)?;
    for m in machine.motors() {
        let supply = part_of(named, m.id, "motor_supply", shared.supply);
        let motor = part_of(named, m.id, "motor", shared.motor);
        let track = magnet_track_weight(resolved, &motor, &supply);
        let mass = motor_mass_for(&motor_config(named, m.id)?, &motor, &supply).map(|mass| mass + track);
        add("motor", &motor, 1.0, mass, &supply);
        let gearbox = part_of(named, m.id, "gearbox", shared.gearbox);
        add("gearbox", &gearbox, 1.0, gearbox_mass(&gearbox), &supply);
        add("drive", &part_of(named, m.id, "drive", shared.drive), 1.0, None, &supply);
        for element in ELEMENTS.iter().filter(|e| e.per_motor) {
            let name = part_of(named, m.id, element.key, shared.element(element.key));
            let mass = elements::find(element.key, &name).and_then(|(row, _, _)| elements::mass(&row));
            add(element.key, &name, 1.0, mass, "");
        }
    }
    if let Some(pieces) = mech_axis_parts(shared.axis) {
        for ((name, count), written) in pieces.iter().zip(shared.axis.split('+')) {
            let screw = screw_row(name).map(|r| screw_weight(resolved, &r));
            let screw = screw.or_else(|| cylinder_row(name).and_then(|r| cylinder_weight(resolved, &r)));
            let mass = screw.or_else(|| guide_set(written).map(|(r, n)| guide_weight(resolved, &r, n)));
            add("axis", name, *count, mass, "");
        }
    } else {
        add("axis", shared.axis, 1.0, axis_data(shared.axis).map(|axis| axis_weight(resolved, &axis)), "");
    }
    add("belt", shared.belt, 1.0, None, "");
    let motors = machine.motors().len() as f64;
    let travels = || machine.axes().iter().filter(|a| a.unit == "m").map(|a| a.max - a.min);
    let metres = |length: f64| (length * 1e3).round() / 1e3;
    for element in ELEMENTS.iter().filter(|e| !e.per_motor) {
        let Some((row, pieces, _)) = elements::find(element.key, shared.element(element.key)) else { continue };
        let racks = super::mechanics::tables_with(resolved, &elements::RACK_KEYS);
        let count = match element.key {
            "pinion" => racks.len() as f64,
            "rack" => {
                let length = super::number(&row, "length_m").unwrap_or(f64::INFINITY);
                // `[rack_x]` is the rack of the axis x; the one `[rack]` has the machine's longest travel in metres.
                let travel = |rack: &String| {
                    let axes = machine.axes().iter().filter(|a| match rack.strip_prefix("rack_") {
                        Some(id) => a.id == id,
                        None => a.unit == "m",
                    });
                    axes.map(|a| a.max - a.min).fold(0.0, f64::max)
                };
                racks.iter().map(|rack| (travel(rack) / length).ceil().max(1.0)).sum()
            }
            "pulley" => motors,
            "valve" => super::mechanics::tables_with(resolved, &elements::VALVE_KEYS).len() as f64,
            "bearing" => motors,
            // One at each end of every axis in metres, and an encoder beside each.
            "buffer" => 2.0 * travels().count() as f64,
            "scale" => travels().count() as f64,
            // Metres: half the travel and the bend, the chain fixed at the middle of its way; and the rope the drums hold.
            "cable_chain" => {
                let bend = std::f64::consts::PI * super::number(&row, "bend_radius_m").unwrap_or(0.0);
                metres(travels().fold(0.0, f64::max) / 2.0 + bend)
            }
            "rope" => {
                let hoist = resolved.f64("hoist.capacity_m").ok();
                metres(hoist.or_else(|| Some(motors * resolved.f64("winch.capacity_m").ok()?)).unwrap_or(1.0))
            }
            "screw_bearing" => {
                machine.signal_infos().iter().filter(|s| s.id.starts_with("screw.") && s.id.ends_with(".speed")).count()
                    as f64
            }
            _ => pieces,
        };
        add(
            element.key,
            row["part_number"],
            count,
            elements::mass(&row).or_else(|| super::number(&row, "mass_kg_m")).map(|mass| mass * count),
            "",
        );
    }
    if let Some(beam) = profile(shared.beam) {
        let span = resolved.positive("beam.span_m")?;
        add("beam", beam.name, metres(span), Some(beam.mass_per_m * span), "");
    }
    if let Some(stand) = crate::stand::Stand::of(resolved, [0.0; 3])? {
        for (section, length) in &stand.members {
            add("profile", &section.name, metres(*length), Some(section.mass_per_m * length), "");
        }
    }
    Ok(lines)
}

/// The rows of the catalogue that `list` names, as tables of their own: the notes and the header of each, and the parts'
/// rows; of a motor and a drive every table's that has the part number (its shaft, its thermal data).
pub fn used_rows(list: &[Part]) -> Vec<(&'static str, String)> {
    let is = |p: &Part, r: &Row| match p.kind {
        "gearbox" => gearbox_name(r) == p.name.strip_suffix("-r").unwrap_or(&p.name),
        "belt" => p.name.starts_with(&format!("{}-", r["profile"])),
        "beam" | "profile" => r["profile"] == p.name,
        _ => r.get("size").is_some_and(|size| format!("{}-{size}", r["series"]) == p.name),
    };
    let used = |name: &str, r: &Row| {
        list.iter().any(|p| r.get("part_number") == Some(&p.name.as_str()) || (p.table == name && is(p, r)))
    };
    let mut out = Vec::new();
    for (name, text) in super::texts().filter(|(name, _)| name.ends_with(".csv")) {
        let lines = text.lines().filter(|l| !l.starts_with('#') && !l.trim().is_empty());
        let (header, body) = (lines.clone().take(1), lines.skip(1));
        let kept: Vec<&str> = body.zip(rows(text)).filter(|(_, r)| used(name, r)).map(|(line, _)| line).collect();
        if !kept.is_empty() {
            let notes = text.lines().filter(|l| l.starts_with('#'));
            let all = notes.chain(header).chain(kept);
            out.push((name, all.fold(String::new(), |all, line| all + line.trim_end() + "\n")));
        }
    }
    out
}

/// The catalogue table a part is in, and whether its row there is of the company's own. The Siemens motors have a table for the S120 and one for the other supplies.
fn table_of(kind: &str, name: &str, supply: &str) -> (&'static str, bool) {
    let size = |r: &Row| format!("{}-{}", r["series"], r["size"]);
    let number = |r: &Row| r["part_number"] == name;
    if let Some((_, row, file)) = super::other_motors::find(name).filter(|_| kind == "motor") {
        return (file, elements::is_own(&row));
    }
    if let Some((row, _, file)) = elements::find(kind, name) {
        return (file, elements::is_own(&row));
    }
    table_names()
        .find_map(|file| {
            let (maker, base) = file.split_once('/').unwrap_or_default();
            let find = |is: &dyn Fn(&Row) -> bool| {
                rows(table(file)).iter().find(|r| is(r)).map(|r| (file, r.get(super::own::OWN) == Some(&"1")))
            };
            let starts = |prefixes: &[&str]| prefixes.iter().any(|p| base.starts_with(p));
            match kind {
                "motor"
                    if starts(&["motors_", "linear_motors_", "torque_motors_"])
                        && (maker != "siemens"
                            || base.contains("_s120") == (supply == "s120")
                            || starts(&["linear", "torque"])) =>
                {
                    find(&number)
                }
                "drive" if starts(&["drives_", "converters_", "motor_modules_"]) => find(&number),
                "gearbox" if starts(&["gearbox_", "worm_gearboxes."]) && base != "gearbox_mass.csv" => {
                    find(&|r| gearbox_name(r) == name.strip_suffix("-r").unwrap_or(name))
                }
                "axis" if starts(&["ball_screws.", "linear_guides.", "electric_cylinders."]) => find(&number),
                "axis" if starts(&["belt_axes.", "belt_axes_"]) => find(&|r| size(r) == name),
                "beam" | "profile" if matches!(base, "profiles.csv" | "strut_profiles.csv") => {
                    find(&|r| r["profile"] == name)
                }
                // A width between the standard ones is interpolated: the profile is what the table has.
                "belt" if file == "megadyne/belts.csv" => find(&|r| name.starts_with(&format!("{}-", r["profile"]))),
                _ => None,
            }
        })
        .unwrap_or_default()
}
