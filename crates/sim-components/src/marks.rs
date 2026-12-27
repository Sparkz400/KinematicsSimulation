//! What every front end shows beside a verdict, so that a pass on catalogue data reads differently from a pass on an
//! estimate: where its limit comes from (`Source`, from the config's comment tags as `report::sources` reads them, the
//! parts named in `[parts]` and what was set on top), its unit, notes that keep a figure from being misread, the checks
//! the config asks for that were not judged (`NotJudged`), and the counts a summary or banner gives.
//!
//! `Verdict` and `RatingCheck` stay as they are; this is a side table keyed by check and motor.

use crate::analysis::{Band, Verdict};
use sim_core::{Config, ConfigError, MachineEntry, Translations};
use std::collections::BTreeMap;

/// Where a value comes from, weakest last: a limit is as good as the weakest value behind it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Source {
    /// Printed by a maker (`[catalogue]`, or brought by a catalogue part in `[parts]`).
    Catalogue,
    /// A datum attributed to a published dataset. This does not certify its accuracy.
    Dataset,
    /// Measured from the CAD model (`[cad]`).
    Cad,
    /// Worked out of values with a stated source by a stated calculation (`[derived]`); one an estimate goes into is an
    /// estimate.
    Derived,
    /// Fixed by what the check is (a share of 1 of a curve, no tooth jump, the stepper's pull-out angle), or a
    /// requirement the config sets (`[requirement]`: the required life), a choice and no datum that could be wrong.
    Fixed,
    /// A decision of the design (`[chosen]`: a dimension, the task, a gain), and no datum that could be wrong.
    Chosen,
    /// Set for this run (`--set`, an edit in the app) on top of the file.
    Set,
    /// No tag says.
    NotStated,
    /// `[estimate]`, or a comment that tags it both catalogue and estimate (which is which is only in its words).
    Estimate,
    /// A comment calls it a placeholder.
    Placeholder,
}

impl Source {
    /// The id the CSV, Python and JSON carry: "catalogue", "cad", "derived", "fixed", "chosen", "set", "not-stated",
    /// "estimate", "placeholder".
    pub fn id(self) -> &'static str {
        match self {
            Source::Catalogue => "catalogue",
            Source::Dataset => "dataset",
            Source::Cad => "cad",
            Source::Derived => "derived",
            Source::Fixed => "fixed",
            Source::Chosen => "chosen",
            Source::Set => "set",
            Source::NotStated => "not-stated",
            Source::Estimate => "estimate",
            Source::Placeholder => "placeholder",
        }
    }

    /// Its label key, "source-<id>".
    pub fn key(self) -> String {
        format!("source-{}", self.id())
    }

    /// Weaker than the catalogue's: a pass on it rests on a value nobody printed.
    pub fn uncertain(self) -> bool {
        self >= Source::NotStated
    }

    /// The source a comment tag of `report::sources` stands for, the weakest it names ("[catalogue] / [estimate]" is an
    /// estimate); "[requirement]" is `Fixed`.
    pub fn of_tag(tag: &str) -> Self {
        [
            ("[placeholder]", Source::Placeholder),
            ("[estimate]", Source::Estimate),
            ("[chosen]", Source::Chosen),
            ("[requirement]", Source::Fixed),
            ("[derived]", Source::Derived),
            ("[cad]", Source::Cad),
            ("[source]", Source::Dataset),
            ("[catalogue]", Source::Catalogue),
        ]
        .into_iter()
        .find(|(t, _)| tag.contains(t))
        .map_or(Source::NotStated, |(_, s)| s)
    }
}

/// Where a value of the run comes from, as `report` lists the inputs.
#[derive(Debug, Clone, PartialEq)]
pub enum Origin {
    /// Set on top of the file.
    Set,
    /// Brought by a part named in `[parts]`.
    Parts,
    /// The file's own comment tag (`report::sources`).
    Tag(String),
    None,
}

/// The origins of a run's values: the file `text` (its comments), the config `named` with the parts named for this run
/// and not yet resolved, and the config the run uses, `resolved`.
pub struct Origins {
    tags: BTreeMap<String, String>,
    file: Option<Config>,
    named: Config,
    from_parts: Config,
    resolved: Config,
    /// A catalogue gearbox is named (for the machine or a motor): a gearbox rating it does not bring is kept from the
    /// file, and judges the new gearbox (`catalog::estimated_gearbox_data`).
    gearbox_named: bool,
    /// The machine's own checks (`Machine::rating_checks`, and a cam's, `analysis::cam_checks`): check, motor and the
    /// config values its limit comes from (`RatingCheck::limit_keys`).
    own_checks: Vec<(&'static str, Option<usize>, Vec<String>)>,
}

/// The ratings `catalog::apply_gearbox` leaves as they are where the gearbox's row prints none (the pulley bearing's
/// always; n2B with the torque it is stated at), as `catalog::estimated_gearbox_data` lists them.
const KEPT_GEARBOX_RATINGS: [&str; 6] = [
    "ratings.gearbox_max_input_speed_rpm",
    "ratings.gearbox_rated_input_speed_rpm",
    "ratings.shaft_max_radial_load_n",
    "ratings.pulley_bearing_load_rating_n",
    "ratings.gearbox_reference_speed_rpm",
    "ratings.gearbox_life_reference_torque_nm",
];

impl Origins {
    pub fn new(entry: &MachineEntry, text: &str, named: &Config, resolved: &Config) -> Result<Self, ConfigError> {
        let gearbox =
            |cfg: &Config, path: &str| cfg.get(path).ok().and_then(|v| v.as_str()).is_some_and(|s| !s.is_empty());
        let motor_gearbox = named.get("parts").ok().and_then(|p| p.as_table()).is_some_and(|parts| {
            parts.iter().any(|(id, own)| own.is_table() && gearbox(named, &format!("parts.{id}.gearbox")))
        });
        let machine = (entry.build)(resolved)?;
        let own_checks = machine
            .rating_checks()
            .into_iter()
            .chain(crate::analysis::cam_checks(machine.as_ref()).into_iter().map(|(c, _)| c))
            .map(|c| (c.check, c.motor, c.limit_keys))
            .collect();
        Ok(Self {
            own_checks,
            tags: crate::report::sources(text),
            file: Config::parse(text).ok(),
            from_parts: crate::catalog::resolve(entry, named)?,
            named: named.clone(),
            resolved: resolved.clone(),
            gearbox_named: gearbox(named, "parts.gearbox") || motor_gearbox,
        })
    }

    pub fn of(&self, path: &str) -> Origin {
        let (in_file, before, brought, used) = (
            self.file.as_ref().and_then(|f| f.get(path).ok()),
            self.named.get(path).ok(),
            self.from_parts.get(path).ok(),
            self.resolved.get(path).ok(),
        );
        // `[parts]` itself is emptied by resolving: its names are judged before.
        let parts = path.starts_with("parts.");
        if (!parts && used != brought) || (brought == before && before != in_file) || (parts && before != in_file) {
            Origin::Set
        } else if !parts && brought != before {
            Origin::Parts
        } else {
            crate::report::mark(&self.tags, path).map_or(Origin::None, |t| Origin::Tag(t.clone()))
        }
    }

    pub fn source(&self, path: &str) -> Source {
        match self.of(path) {
            Origin::Set => Source::Set,
            Origin::Parts => self.brought(path, None),
            // A rating no catalogue gearbox brought, kept from the file: whatever its tag, it was not printed for the
            // gearbox named.
            _ if self.gearbox_named && KEPT_GEARBOX_RATINGS.contains(&path) => Source::Estimate,
            Origin::Tag(tag) => Source::of_tag(&tag),
            Origin::None => Source::NotStated,
        }
    }

    /// The source of a value a part named in `[parts]`, or in motor `id`'s own `[parts.<id>]`, brings.
    fn brought(&self, path: &str, id: Option<&str>) -> Source {
        let name = |key: &str| {
            let of = |path: String| {
                self.named.get(&path).ok().and_then(|v| v.as_str()).filter(|name| !name.is_empty()).map(String::from)
            };
            id.and_then(|id| of(format!("parts.{id}.{key}"))).or_else(|| of(format!("parts.{key}"))).unwrap_or_default()
        };
        let derived = crate::catalog::is_worked_out(path, &name("motor"), &name("motor_supply"));
        if derived { Source::Derived } else { Source::Catalogue }
    }

    /// The source of `path` as motor `motor` (its id) sees it: its own `[<table>.<id>]` value where it has one, a value
    /// its own `[parts.<id>]` brings (catalogue), else the shared one. `None` where the config has no such value.
    fn source_for(&self, path: &str, motor: Option<&str>) -> Option<Source> {
        if let (Some(id), Some((table, key))) = (motor, path.split_once('.')) {
            let own = format!("{table}.{id}.{key}");
            if self.resolved.get(&own).is_ok() {
                return Some(self.source(&own));
            }
            let seen = crate::catalog::motor_config(&self.resolved, id).ok()?;
            if seen.get(path).ok() != self.resolved.get(path).ok() {
                return seen.get(path).is_ok().then(|| self.brought(path, Some(id)));
            }
        }
        self.resolved.get(path).is_ok().then(|| self.source(path))
    }

    /// Where the limit of `v` comes from: the weakest of the values behind it, the machine's own check's
    /// (`RatingCheck::limit_keys`) or `LIMIT_KEYS`; "fixed" where the list is empty, "not stated" where the config has
    /// none of them. `motors` are the machine's motor ids.
    pub fn verdict(&self, v: &Verdict, motors: &[&str]) -> Source {
        let motor = v.motor.and_then(|k| motors.get(k).copied());
        let own = self.own_checks.iter().find(|(check, m, _)| *check == v.check && *m == v.motor);
        let keys: Vec<&str> = match (own, LIMIT_KEYS.iter().find(|(check, _)| *check == v.check)) {
            (Some((_, _, keys)), _) => keys.iter().map(String::as_str).collect(),
            (None, Some((_, keys))) => keys.to_vec(),
            (None, None) => return Source::NotStated,
        };
        if keys.is_empty() {
            return Source::Fixed;
        }
        let mut sources = keys.iter().filter_map(|k| self.source_for(k, motor));
        // The own parts' clearance stands in for the obstacles' where the config gives it (`collision::own_limit`).
        let source = if v.check == "self-collision" { sources.next() } else { sources.max() };
        source.unwrap_or(Source::NotStated)
    }
}

/// The values behind the limit of each check `analysis::verdicts` makes itself; an empty list: a limit fixed by what
/// the check is. A life's limit is the required life, a requirement (`[requirement]`) and no datum; how long the part
/// lasts rests on its load rating, so a life lists that, not the required life.
pub const LIMIT_KEYS: &[(&str, &[&str])] = &[
    ("motor-peak", &["drive.peak_torque_nm", "drive.no_load_speed_rad_s"]),
    ("motor-thermal", &["motor.rated_temperature_rise_k"]),
    ("stepper-synchronism", &[]),
    ("stepper-torque-reserve", &["ratings.stepper_torque_reserve"]),
    (
        "motor-s1",
        &["drive.rated_torque_nm", "drive.rated_speed_rad_s", "motor.s1_curve_torque_nm", "motor.stall_current_a"],
    ),
    ("motor-speed", &["drive.max_speed_rad_s"]),
    ("drive-current", &["ratings.drive_rated_current_a"]),
    ("buffer-energy", &["hard_stop.buffer_energy_j"]),
    ("buffer-mass", &["hard_stop.buffer_mass_min_kg", "hard_stop.buffer_mass_max_kg"]),
    ("drive-peak-current", &["ratings.drive_max_current_a"]),
    ("drive-overload", &["ratings.drive_base_load_current_a", "ratings.drive_max_current_a"]),
    ("pulley-torque", &["ratings.pulley_max_torque_nm"]),
    ("gearbox-radial-load", &["ratings.shaft_max_radial_load_n"]),
    ("gearbox-continuous", &["ratings.gearbox_rated_torque_nm"]),
    ("gearbox-input-speed", &["ratings.gearbox_max_input_speed_rpm"]),
    ("gearbox-thermal-speed", &["ratings.gearbox_rated_input_speed_rpm"]),
    ("gearbox-peak", &["ratings.gearbox_max_torque_nm"]),
    ("pulley-bearing-life", &["ratings.pulley_bearing_load_rating_n"]),
    (
        "gearbox-life",
        &[
            "ratings.gearbox_rated_torque_nm",
            "ratings.gearbox_reference_speed_rpm",
            "ratings.gearbox_life_reference_torque_nm",
        ],
    ),
    (
        "gearbox-gearing-life",
        &[
            "ratings.gearbox_rated_torque_nm",
            "ratings.gearbox_max_torque_nm",
            "ratings.gearbox_gearing_wohler_exponent",
        ],
    ),
    ("motor-bearing-life", &["ratings.motor_bearing_load_rating_n"]),
    ("guide-life", &["ratings.guide_dynamic_load_rating_n"]),
    (
        "belt-tooth-load",
        &[
            "ratings.belt_tooth_load_n_cm",
            "ratings.belt_tooth_load_rpm",
            "ratings.belt_width_mm",
            "ratings.belt_service_factor",
        ],
    ),
    ("dc-link-energy", &["ratings.dc_link_capacitance_uf", "ratings.braking_threshold_v", "drive.bus_voltage_v"]),
    ("braking-resistor-continuous", &["ratings.braking_resistor_continuous_w"]),
    ("braking-resistor-peak", &["ratings.braking_resistor_peak_w"]),
    ("dc-link-overvoltage", &["ratings.dc_link_overvoltage_v"]),
    ("line-module-continuous", &["ratings.line_module_rated_power_w"]),
    ("line-module-peak", &["ratings.line_module_max_power_w"]),
    ("settling", &["ratings.settling_tolerance_m"]),
    ("settling-angle", &["ratings.settling_tolerance_rad"]),
    ("tracking", &["ratings.tracking_tolerance_m"]),
    ("tracking-angle", &["ratings.tracking_tolerance_rad"]),
    (
        "gripper-hold",
        &[
            "ratings.gripper_safety_factor",
            "gripper.holding_pressure_pa",
            "gripper.cup_area_m2",
            "gripper.friction_coefficient",
        ],
    ),
    ("tool-coupling-force", &["tool_changer.max_force_n"]),
    ("tool-coupling-moment", &["tool_changer.max_moment_nm"]),
    ("part-slip", &["ratings.part_slip_tolerance_m"]),
    ("part-placed", &["ratings.part_place_tolerance_m"]),
    ("brake-holds-alone", &["motor.brake_torque_nm"]),
    ("brake-reserve", &["motor.brake_torque_nm"]),
    ("attachment-wear", &["ratings.required_life_h"]),
    ("attachment-damage", &["ratings.required_life_h"]),
    ("stand-first-mode", &["ratings.stand_min_frequency_hz"]),
    ("strut-buckling", &["strength.strut"]),
    ("strut-tension", &["strength.strut"]),
    ("weld-static", &["strength.weld"]),
    ("weld-fatigue", &["strength.weld", "strength.fatigue_safety_factor"]),
    ("bolt-stress", &["strength.bolt"]),
    ("bolt-opening", &["strength.bolt"]),
    ("bolt-slip", &["strength.bolt"]),
    ("bolt-fatigue", &["strength.bolt"]),
    ("stand-buckling", &["ratings.stand_min_buckling_factor"]),
    ("stand-lateral-buckling", &["ratings.stand_min_buckling_factor"]),
    (
        "stand-fatigue",
        &[
            "strength.stand_detail_category_pa",
            "strength.stand_aluminium_category_pa",
            "strength.fatigue_safety_factor",
        ],
    ),
    ("product-tip", &["payload.product.base_m", "payload.product.centre_height_m"]),
    ("product-slip", &["payload.product.friction_coefficient"]),
    ("liquid-spill", &["payload.liquid.freeboard_m"]),
    ("belt-tension", &["ratings.belt_max_tension_n"]),
    ("belt-least-tension", &["ratings.belt_min_tension_n"]),
    ("belt-tooth-jump", &[]),
    ("belt-span-resonance", &["ratings.belt_span_resonance_band"]),
    ("collision", &["profile.min_clearance_m"]),
    ("self-collision", &["profile.min_own_clearance_m", "profile.min_clearance_m"]),
    ("fits-space", &["space.centre_m", "space.size_m"]),
    ("supply-power", &["ratings.max_mean_power_w"]),
    ("press-force", &["force_control.tolerance_n"]),
    ("press-overshoot", &["ratings.press_max_overshoot"]),
    ("press-travel", &[]),
    ("press-margin", &["ratings.press_min_phase_margin_deg"]),
    ("singularity", &["ratings.max_condition_number"]),
    ("guide-load", &["ratings.guide_max_load_n"]),
    ("gearbox-thermal", &["thermal.gearbox_max_rise_k"]),
    ("guide-thermal", &["thermal.guide_max_rise_k"]),
    ("thermal-warm-start", &[]),
    ("thermal-cycle-repeat", &[]),
    ("pick-tracking", &["conveyor.tracking_tolerance_m"]),
    ("parts-missed", &[]),
    ("drive-trip", &[]),
    ("stopping-distance", &["ratings.max_stopping_distance_m"]),
    ("stop-dc-link", &["ratings.dc_link_overvoltage_v"]),
    ("brake-work", &["ratings.brake_max_work_j"]),
];

/// The unit of the value and the limit of each check `analysis::verdicts` makes itself, as the CSV writes it ("1": a
/// share or a count). A machine's own check takes its signal's (`unit`).
pub const UNITS: &[(&str, &str)] = &[
    ("motor-peak", "1"),
    ("motor-thermal", "K"),
    ("stepper-synchronism", "rad"),
    ("stepper-torque-reserve", "1"),
    ("motor-s1", "N m"),
    ("motor-speed", "rad/s"),
    ("drive-current", "A"),
    ("buffer-energy", "J"),
    ("buffer-mass", "1"),
    ("drive-peak-current", "A"),
    ("drive-overload", "1"),
    ("pulley-torque", "N m"),
    ("gearbox-radial-load", "N"),
    ("gearbox-continuous", "N m"),
    ("gearbox-input-speed", "rpm"),
    ("gearbox-thermal-speed", "rpm"),
    ("gearbox-peak", "N m"),
    ("pulley-bearing-life", "h"),
    ("gearbox-life", "h"),
    ("gearbox-gearing-life", "h"),
    ("motor-bearing-life", "h"),
    ("guide-life", "h"),
    ("belt-tooth-load", "1"),
    ("dc-link-energy", "J"),
    ("braking-resistor-continuous", "W"),
    ("braking-resistor-peak", "W"),
    ("dc-link-overvoltage", "V"),
    ("line-module-continuous", "W"),
    ("line-module-peak", "W"),
    ("settling", "m"),
    ("settling-angle", "rad"),
    ("tracking", "m"),
    ("tracking-angle", "rad"),
    ("gripper-hold", "N"),
    ("tool-coupling-force", "N"),
    ("tool-coupling-moment", "N m"),
    ("part-slip", "m"),
    ("part-placed", "m"),
    ("brake-holds-alone", "N m"),
    ("brake-reserve", "N m"),
    ("attachment-wear", "m"),
    ("attachment-damage", "1"),
    ("stand-first-mode", "Hz"),
    ("strut-buckling", "1"),
    ("strut-tension", "1"),
    ("weld-static", "1"),
    ("weld-fatigue", "1"),
    ("bolt-stress", "1"),
    ("bolt-opening", "1"),
    ("bolt-slip", "1"),
    ("bolt-fatigue", "1"),
    ("stand-buckling", "1"),
    ("stand-lateral-buckling", "1"),
    ("stand-fatigue", "1"),
    ("product-tip", "1"),
    ("liquid-spill", "m"),
    ("product-slip", "1"),
    ("belt-tension", "N"),
    ("belt-least-tension", "N"),
    ("belt-tooth-jump", "1"),
    ("belt-span-resonance", "1"),
    ("collision", "m"),
    ("self-collision", "m"),
    ("fits-space", "m"),
    ("supply-power", "W"),
    ("press-force", "N"),
    ("press-overshoot", "1"),
    ("press-travel", "m"),
    ("press-margin", "deg"),
    ("singularity", "1"),
    ("guide-load", "N"),
    ("gearbox-thermal", "K"),
    ("guide-thermal", "K"),
    ("thermal-warm-start", "K"),
    ("thermal-cycle-repeat", "K"),
    ("pick-tracking", "m"),
    ("parts-missed", "1/min"),
    ("drive-trip", "1"),
    ("stopping-distance", "m"),
    ("stop-dc-link", "V"),
    ("brake-work", "J"),
];

/// The unit of a verdict's value and limit: `UNITS`, m/s for "motor-speed" of a linear motor, and for a machine's own
/// check (`Machine::rating_checks`) its signal's unit, h for a life. Empty where none is known.
pub fn unit(machine: &dyn sim_core::Machine, v: &Verdict) -> String {
    if v.check == "motor-speed" && v.motor.is_some_and(|k| machine.motor_linear(k)) {
        return "m/s".into();
    }
    if let Some((_, unit)) = UNITS.iter().find(|(check, _)| *check == v.check) {
        return (*unit).into();
    }
    let Some(own) = machine.rating_checks().into_iter().find(|c| c.check == v.check) else { return String::new() };
    if own.life {
        return "h".into();
    }
    // A signal without a unit is a share or a ratio.
    machine
        .signal_infos()
        .into_iter()
        .find(|s| s.id == own.signal)
        .map_or(String::new(), |s| if s.unit.is_empty() { "1".into() } else { s.unit })
}

/// Above this a life is shown as "> 1e6 h": 114 years, beyond any machine's service, and far beyond the load ratios the
/// rating formulas (ISO 281, a gear's Wöhler line) were fitted to. Such a figure says the part does not wear out on
/// this cycle, not when it would. The computation and the CSV keep the number.
pub const LIFE_CAP_H: f64 = 1e6;

/// Whether a verdict's value is a life above `LIFE_CAP_H`.
pub fn life_above_cap(v: &Verdict) -> bool {
    v.check.ends_with("-life") && v.value > LIFE_CAP_H
}

/// What keeps a row from being misread.
#[derive(Debug, Clone, PartialEq)]
pub enum Note {
    /// A life above `LIFE_CAP_H`.
    LifeAboveCap,
    /// "dc-link-energy" at its room: the link is full and the resistor takes the rest (not "at its limit").
    LinkFull,
    /// Passes as written, fails with a value at one of its bounds.
    FailsWithinBounds,
    /// Only a run at a bound brought the check up; the config as it is has no such row.
    OnlyAtBounds,
    /// Its room to the limit is smaller than the numerics may have it wrong (`numerics::study`).
    WithinNumericalError,
    /// The machine's own words on the check, `check-note-<check>` (what its value is, where that is not plain).
    Check(String),
}

impl Note {
    /// The id the CSV, Python and JSON carry: "life-above-1e6-h", "link-full", "fails-within-bounds",
    /// "only-at-bounds", "within-numerical-error", or the check's note key.
    pub fn id(&self) -> String {
        match self {
            Note::LifeAboveCap => "life-above-1e6-h".into(),
            Note::LinkFull => "link-full".into(),
            Note::FailsWithinBounds => "fails-within-bounds".into(),
            Note::OnlyAtBounds => "only-at-bounds".into(),
            Note::WithinNumericalError => "within-numerical-error".into(),
            Note::Check(key) => key.clone(),
        }
    }

    pub fn text(&self, tr: &Translations) -> String {
        match self {
            Note::Check(key) => tr.tr(key).to_string(),
            other => tr.tr(&format!("note-{}", other.id())).to_string(),
        }
    }
}

/// The notes of a row: `band` as `analysis::verdict_bands` gives it, `banded` whether the bands were run at all.
pub fn notes(band: &Band, banded: bool, tr: &Translations) -> Vec<Note> {
    let v = &band.verdict;
    let mut out = Vec::new();
    if !band.nominal {
        out.push(Note::OnlyAtBounds);
    } else if banded && v.ok && !band.ok {
        out.push(Note::FailsWithinBounds);
    }
    if band.numerical.is_some_and(|n| n.undecided) {
        out.push(Note::WithinNumericalError);
    }
    if life_above_cap(v) {
        out.push(Note::LifeAboveCap);
    }
    // The link fills to its room where a resistor takes the rest: a pass there is no figure at its limit.
    if v.check == "dc-link-energy" && v.ok && v.value >= v.limit {
        out.push(Note::LinkFull);
    }
    let own = format!("check-note-{}", v.check);
    if tr.has(&own) {
        out.push(Note::Check(own));
    }
    out
}

/// A check the config asks for that has no row, and why: it was not judged, or the machine's construction answers it.
#[derive(Debug, Clone, PartialEq)]
pub struct NotJudged {
    pub check: &'static str,
    pub motor: Option<usize>,
    /// Its label key, "not-judged-<reason>": "missing" (with the ratings missing in `detail`), "no-axis-m",
    /// "no-axis-rad", "no-dwell", "no-motion", "stop-only", "no-own-parts", "never-held". Or the answer itself,
    /// "own-parts-<why>" (`Machine::own_parts_apart`).
    pub reason: &'static str,
    pub detail: String,
}

impl NotJudged {
    /// Whether the check could be judged here and is not: a rating missing ("missing"), a check `sim-cli stop` alone
    /// judges ("stop-only"), or a pick that never held its part ("never-held"). Every other reason says the machine or
    /// its cycle has nothing the check could judge (no axis of the kind, no dwell, no motion of the setpoint, no load across the guide, no two own parts): listed, but no gap
    /// in the sign-off (`report`'s count, the MCP `passed`).
    pub fn is_gap(&self) -> bool {
        matches!(self.reason, "not-judged-missing" | "not-judged-stop-only" | "not-judged-never-held")
    }

    /// Whether the machine's construction answers the check whatever the pose: nothing is open, and it counts as neither
    /// judged nor not judged.
    pub fn is_answer(&self) -> bool {
        self.reason.starts_with("own-parts-")
    }

    pub fn text(&self, tr: &Translations) -> String {
        tr.tr_arg(self.reason, &self.detail)
    }
}

/// How many of `rows` were not judged, for `Counts::of`.
pub fn open(rows: &[NotJudged]) -> usize {
    rows.iter().filter(|n| !n.is_answer()).count()
}

/// Checks that need several ratings: (check, judged per motor, the ratings that ask for it, the ratings it needs
/// besides). Listed as not judged where every rating that asks for it and some it needs are there, but not all;
/// "gearbox-life" not for a motor whose gear the machine judges as a strain wave gear ("strain-wave-life").
const NEEDS: &[(&str, bool, &[&str], &[&str])] = &[
    (
        "gearbox-life",
        true,
        &["ratings.required_life_h"],
        &["ratings.gearbox_rated_torque_nm", "ratings.gearbox_reference_speed_rpm"],
    ),
    // Its own rating is the exponent: rated and maximum torque are there for "gearbox-continuous" and "gearbox-peak".
    (
        "gearbox-gearing-life",
        true,
        &["ratings.required_life_h", "ratings.gearbox_gearing_wohler_exponent"],
        &["ratings.gearbox_rated_torque_nm", "ratings.gearbox_max_torque_nm"],
    ),
    (
        "belt-tooth-load",
        true,
        &[],
        &[
            "ratings.belt_tooth_load_n_cm",
            "ratings.belt_tooth_load_rpm",
            "ratings.belt_width_mm",
            "ratings.belt_service_factor",
        ],
    ),
    ("dc-link-energy", true, &[], &["ratings.dc_link_capacitance_uf", "ratings.braking_threshold_v"]),
];

/// The checks `cfg` (resolved) asks for that `rows` (check and motor of each verdict of the config as it is) have no
/// row of:
/// - a check whose ratings are there in part (`NEEDS`: a web unwind machine's gearbox life without a reference speed;
///   not the gearbox life of a strain wave gear, which "strain-wave-life" judges);
/// - "gripper-hold" where the config has a vacuum gripper or a product hanging under a cup, but not all the hold needs
///   (`gripper::hold_lacks`);
/// - "gripper-hold", "product-tip" and "product-slip" where the cycle or the conveyor picks a part that the run never held
///   (`gripper::asked_of_the_held`);
/// - "part-slip" and "part-placed" where the gripper is simulated (effects.gripper_dynamics) without their tolerance;
/// - "settling" and "tracking" (and their "-angle" twins) on a machine with no axis in m (in rad): nothing to judge, so
///   `analysis::verdicts` makes no row; nor for "settling" where the pass never dwelt (`CycleLoad::undwelt`: a conveyor's
///   grips follow the belt), nor for "tracking" where its setpoint never moved (`CycleLoad::unmoved`);
/// - "guide-load" and "guide-life" where the machine reports guide loads but the model puts no load across any guide
///   (an axis along the weight without an overhang: the vertical lift), so that neither is worked out;
/// - "guide-load" again, beside its row, where rods pull off their guide's centre (`geometry.rod_joint_*_m`) and the
///   guide's moment ratings are missing: the row is then of the force alone;
/// - "self-collision" where the machine's parts can never meet, with the reason (`Machine::own_parts_apart`), or where it has
///   no two parts not joined at its start pose, and the config has its limit (`collision::own_limit`, which every config
///   that runs has);
/// - "attachment-wear" and "attachment-damage" of a shaft attachment with `damage` but without the limit or the life;
/// - "stopping-distance" and, with the DC link simulated, "stop-dc-link" where the config rates the stop, and per braked
///   motor "brake-work" where it rates the brake's (`ratings.brake_max_work_j`): they are
///   judged by `sim-cli stop` (`stop::study`) alone.
///
/// A check none of whose ratings the config has is not listed: it is not asked for.
pub fn not_judged<'a>(
    entry: &MachineEntry,
    cfg: &Config,
    rows: impl IntoIterator<Item = (&'a str, Option<usize>)>,
) -> Result<Vec<NotJudged>, ConfigError> {
    let machine = (entry.build)(cfg)?;
    let rows: Vec<(&str, Option<usize>)> = rows.into_iter().collect();
    let has_row = |check: &str, motor: Option<usize>| {
        rows.iter().any(|&(c, m)| c == check && (m.is_none() || motor.is_none() || m == motor))
    };
    let mut out = Vec::new();
    // A strain wave gear's life is its own check (Harmonic Drive's formula), in place of a planetary's.
    let own = machine.rating_checks();
    let strain_wave = |motor: Option<usize>| own.iter().any(|c| c.check == "strain-wave-life" && c.motor == motor);
    for &(check, per_motor, asking, needed) in NEEDS {
        let ids: Vec<Option<usize>> =
            if per_motor { (0..machine.motors().len()).map(Some).collect() } else { vec![None] };
        for motor in ids {
            if check == "gearbox-life" && strain_wave(motor) {
                continue;
            }
            let seen = match motor {
                Some(k) => crate::catalog::motor_config(cfg, machine.motors()[k].id)?,
                None => cfg.clone(),
            };
            let missing: Vec<&str> = needed.iter().copied().filter(|k| seen.get(k).is_err()).collect();
            let asked = asking.iter().all(|k| seen.get(k).is_ok()) && missing.len() < needed.len();
            if asked && !missing.is_empty() && !has_row(check, motor) {
                out.push(NotJudged { check, motor, reason: "not-judged-missing", detail: missing.join(", ") });
            }
        }
    }
    let lacks = crate::gripper::hold_lacks(cfg)?;
    if !lacks.is_empty() && !has_row("gripper-hold", None) {
        let detail = lacks.join(", ");
        out.push(NotJudged { check: "gripper-hold", motor: None, reason: "not-judged-missing", detail });
    }
    for check in crate::gripper::asked_of_the_held(cfg)?.iter().copied().filter(|check| !has_row(check, None)) {
        out.push(NotJudged { check, motor: None, reason: "not-judged-never-held", detail: String::new() });
    }
    for (check, key) in
        [("part-slip", "ratings.part_slip_tolerance_m"), ("part-placed", "ratings.part_place_tolerance_m")]
    {
        if crate::grasp::on(cfg)? && cfg.get(key).is_err() {
            out.push(NotJudged { check, motor: None, reason: "not-judged-missing", detail: key.into() });
        }
    }
    let axes = machine.axes();
    for (rad, reason, checks) in [
        (false, "not-judged-no-axis-m", [("settling", "settling_tolerance_m"), ("tracking", "tracking_tolerance_m")]),
        (
            true,
            "not-judged-no-axis-rad",
            [("settling-angle", "settling_tolerance_rad"), ("tracking-angle", "tracking_tolerance_rad")],
        ),
    ] {
        let none = !axes.iter().any(|a| (a.unit == "rad") == rad);
        for (check, rating) in checks {
            if cfg.get(&format!("ratings.{rating}")).is_ok() && !has_row(check, None) {
                // With an axis of the kind, the pass never dwelt (settling) or its setpoint never moved (tracking).
                let reason = match (none, check.starts_with("settling")) {
                    (true, _) => reason,
                    (false, true) => "not-judged-no-dwell",
                    (false, false) => "not-judged-no-motion",
                };
                out.push(NotJudged { check, motor: None, reason, detail: String::new() });
            }
        }
    }
    // Guides the machine reports, but whose load the model leaves at 0 over the pass (`CycleLoad::guides`).
    if machine.signal_infos().iter().any(|s| s.id.starts_with("axis.") && s.id.ends_with(".guide_load")) {
        // The life's row needs the required life too, and a guide-load row means a guide is loaded: then a life
        // missing has another reason than this one.
        let asked = |check: &str, rating: &str| {
            cfg.get(&format!("ratings.{rating}")).is_ok()
                && (check == "guide-load"
                    || (cfg.get("ratings.required_life_h").is_ok() && !has_row("guide-load", None)))
        };
        for (check, rating) in [("guide-load", "guide_max_load_n"), ("guide-life", "guide_dynamic_load_rating_n")] {
            if asked(check, rating) && !has_row(check, None) {
                let reason = "not-judged-no-guide-load";
                out.push(NotJudged { check, motor: None, reason, detail: String::new() });
            }
        }
    }
    // Rods that pull beside their guide's centre, whose moments the guide has no rating for: its row is of the force alone.
    let off_centre = ["along", "outward", "tangent"]
        .iter()
        .any(|k| cfg.f64(&format!("geometry.rod_joint_{k}_m")).is_ok_and(|offset| offset != 0.0));
    let unrated = ["x", "y", "z"].map(|k| format!("ratings.guide_moment_{k}_nm"));
    let unrated: Vec<String> = unrated.into_iter().filter(|k| cfg.get(k).is_err()).collect();
    if off_centre && !unrated.is_empty() {
        let detail = unrated.join(", ");
        out.push(NotJudged { check: "guide-load", motor: None, reason: "not-judged-missing", detail });
    }
    if cfg.get("profile.min_clearance_m").is_ok() && !has_row("self-collision", None) {
        out.push(NotJudged {
            check: "self-collision",
            motor: None,
            reason: machine.own_parts_apart().unwrap_or("not-judged-no-own-parts"),
            detail: String::new(),
        });
    }
    for (i, motor, limits) in crate::coupling::wear_limits(cfg, machine.as_ref())? {
        let checks = [("attachment-wear", "max_wear_m"), ("attachment-damage", "max_damage")];
        for ((check, key), limit) in checks.into_iter().zip(limits) {
            let detail = match limit {
                None => format!("coupling.{i}.effects.damage.{key}"),
                Some(_) if cfg.get("ratings.required_life_h").is_err() => "ratings.required_life_h".into(),
                Some(_) => continue,
            };
            out.push(NotJudged { check, motor: Some(motor), reason: "not-judged-missing", detail });
        }
    }
    let stop_rated =
        ["ratings.max_stopping_distance_m", "ratings.max_stopping_angle_rad"].iter().any(|k| cfg.get(k).is_ok());
    if stop_rated {
        out.push(NotJudged {
            check: "stopping-distance",
            motor: None,
            reason: "not-judged-stop-only",
            detail: String::new(),
        });
        if cfg.bool("effects.dc_link")? {
            out.push(NotJudged {
                check: "stop-dc-link",
                motor: None,
                reason: "not-judged-stop-only",
                detail: String::new(),
            });
        }
    }
    for (k, motor) in machine.motors().iter().enumerate() {
        if crate::catalog::motor_config(cfg, motor.id)?.get("ratings.brake_max_work_j").is_ok() {
            out.push(NotJudged {
                check: "brake-work",
                motor: Some(k),
                reason: "not-judged-stop-only",
                detail: String::new(),
            });
        }
    }
    Ok(out)
}

/// How a set of verdicts came out, for a summary or a banner.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Counts {
    /// Rows of the config as it is that pass (and, where the bands were run, pass within them).
    pub pass: usize,
    /// Rows that pass as written but fail with a value at a bound (or that only a bound brought up and failed there).
    pub fail_within_bounds: usize,
    pub fail: usize,
    pub not_judged: usize,
    /// Rows that pass, but by less than the numerics may have them wrong (`numerics::study`, where it was asked for).
    pub undecided: usize,
}

impl Counts {
    pub fn of(bands: &[Band], banded: bool, not_judged: usize) -> Self {
        let mut out = Counts { not_judged, ..Counts::default() };
        for b in bands {
            match (b.nominal, b.verdict.ok, banded && !b.ok) {
                (true, false, _) => out.fail += 1,
                (_, _, true) => out.fail_within_bounds += 1,
                (true, true, false) if b.numerical.is_some_and(|n| n.undecided) => out.undecided += 1,
                (true, true, false) => out.pass += 1,
                // Only a bound brought it up, and it passed there: no check of the config as it is.
                (false, _, false) => {}
            }
        }
        out
    }

    /// Every check judged, and every one passed (within the bounds too, and by more than the numerical error, where these
    /// were run).
    pub fn clean(&self) -> bool {
        self.pass > 0 && self.fail + self.fail_within_bounds + self.not_judged + self.undecided == 0
    }

    /// "All 24 checks pass", "22 pass, 2 not judged", "3 of 24 fail, 1 not judged" and so on.
    pub fn text(&self, tr: &Translations) -> String {
        let judged = self.pass + self.fail + self.fail_within_bounds + self.undecided;
        if judged == 0 && self.not_judged == 0 {
            return tr.tr("report-undecided").to_string();
        }
        if self.clean() {
            return tr.tr_arg("verdicts-all-pass", &judged.to_string());
        }
        let mut parts = Vec::new();
        if self.fail > 0 {
            parts.push(tr.tr_arg("verdicts-count-fail", &format!("{} / {judged}", self.fail)));
        } else {
            parts.push(tr.tr_arg("verdicts-count-pass", &self.pass.to_string()));
        }
        if self.fail_within_bounds > 0 {
            parts.push(tr.tr_arg("verdicts-count-within-bounds", &self.fail_within_bounds.to_string()));
        }
        if self.undecided > 0 {
            parts.push(tr.tr_arg("verdicts-count-undecided", &self.undecided.to_string()));
        }
        if self.not_judged > 0 {
            parts.push(tr.tr_arg("verdicts-count-not-judged", &self.not_judged.to_string()));
        }
        parts.join(", ")
    }
}

/// The checks of a run whose limit rests on an estimate, a placeholder or a value no tag names (an untagged value is no
/// better than an estimate), each once: what plain `verdicts` says a run of the bands (`--bands`) would test, as far as
/// the config gives the values bounds.
pub fn on_estimates<'a>(
    origins: &Origins,
    motors: &[&str],
    verdicts: impl IntoIterator<Item = &'a Verdict>,
) -> Vec<&'static str> {
    let mut out = Vec::new();
    for v in verdicts {
        if matches!(origins.verdict(v, motors), Source::NotStated | Source::Estimate | Source::Placeholder)
            && !out.contains(&v.check)
        {
            out.push(v.check);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn en() -> Translations {
        Translations::parse(crate::I18N.iter().find(|(lang, _)| *lang == "en").unwrap().1)
    }

    fn band(check: &'static str, value: f64, limit: f64, ok: bool) -> Band {
        Band::of(Verdict { check, motor: Some(0), value, limit, ok })
    }

    /// A web unwind machine's gearbox life read 6084053913 h (700,000 years) with a margin of +100 %; a full DC link read as a
    /// check at its limit. Each now carries a note, and a life above 1e6 h is shown as such (the number stays).
    #[test]
    fn a_life_beyond_the_cap_and_a_full_link_carry_a_note() {
        let tr = en();
        let ids = |b: &Band| notes(b, false, &tr).iter().map(Note::id).collect::<Vec<_>>();
        assert_eq!(ids(&band("gearbox-life", 6_084_053_913.0, 20_000.0, true)), ["life-above-1e6-h"]);
        assert!(ids(&band("gearbox-life", 999_999.0, 20_000.0, true)).is_empty());
        assert!(ids(&band("motor-thermal", 2e6, 100.0, false)).is_empty(), "only a life is capped");
        assert_eq!(ids(&band("dc-link-energy", 16.57, 16.57, true)), ["link-full"]);
        assert!(ids(&band("dc-link-energy", 5.2, 9.9, true)).is_empty());
        for b in [band("gearbox-life", 7e9, 2e4, true), band("dc-link-energy", 1.0, 1.0, true)] {
            assert!(notes(&b, false, &tr).iter().all(|n| !n.text(&tr).starts_with("note-")), "a label for each");
        }
    }

    /// With the bands run, a pass that fails at a bound says so; a check only a bound brought up says that.
    #[test]
    fn a_pass_that_fails_within_bounds_says_so() {
        let tr = en();
        let mut b = band("thermal-warm-start", 0.019, 0.1, true);
        b.ok = false;
        assert_eq!(notes(&b, true, &tr), [Note::FailsWithinBounds]);
        assert!(notes(&b, false, &tr).is_empty(), "no bands run, nothing to say");
        b.nominal = false;
        assert_eq!(notes(&b, true, &tr), [Note::OnlyAtBounds]);
        let mut own = Translations::default();
        own.add("check-note-rope-min-tension = the shortfall");
        assert_eq!(notes(&band("rope-min-tension", 0.0, 0.0, true), false, &own)[0].text(&own), "the shortfall");
    }

    /// The banner said "All 24 checks pass" with checks not judged, and so did the report; with the bands run, a pass
    /// that fails within them was counted as a pass.
    #[test]
    fn the_counts_never_say_all_pass_with_a_check_not_judged() {
        let tr = en();
        let none = Counts::of(&[], false, 0);
        assert!(!none.clean(), "{}", none.text(&tr));
        assert_ne!(none.text(&tr), "All 0 checks pass");
        let passes: Vec<Band> = (0..22).map(|_| band("motor-peak", 0.5, 1.0, true)).collect();
        assert_eq!(Counts::of(&passes, false, 0).text(&tr), "All 22 checks pass");
        assert_eq!(Counts::of(&passes, false, 2).text(&tr), "22 pass, 2 not judged");
        let mut within = passes.clone();
        within[0].ok = false;
        let counts = Counts::of(&within, true, 0);
        assert_eq!((counts.pass, counts.fail_within_bounds, counts.clean()), (21, 1, false));
        assert_eq!(counts.text(&tr), "21 pass, 1 fail within bounds");
        assert_eq!(Counts::of(&within, false, 0).text(&tr), "All 22 checks pass", "no bands, no such count");
        let mut failing = passes;
        failing[0] = band("motor-peak", 1.5, 1.0, false);
        failing[1].nominal = false;
        assert_eq!(Counts::of(&failing, false, 1).text(&tr), "1 / 21 fail, 1 not judged");
    }

    /// A tag pair is never catalogue; a comment that calls a value a placeholder is one.
    #[test]
    fn the_weakest_tag_names_the_source() {
        assert_eq!(Source::of_tag("[catalogue]"), Source::Catalogue);
        assert_eq!(Source::of_tag("[catalogue] / [estimate]"), Source::Estimate);
        assert_eq!(Source::of_tag("[placeholder] / [catalogue]"), Source::Placeholder);
        assert_eq!(Source::of_tag("[cad]"), Source::Cad);
        assert_eq!(Source::of_tag("[requirement]"), Source::Fixed);
        assert_eq!(Source::of_tag("[requirement] / [estimate]"), Source::Estimate);
        assert_eq!(Source::of_tag("[derived]"), Source::Derived);
        assert_eq!(Source::of_tag("[chosen] / [catalogue]"), Source::Chosen);
        assert_eq!(Source::of_tag("[derived] / [estimate]"), Source::Estimate);
        assert!(!Source::Derived.uncertain() && !Source::Chosen.uncertain());
        assert!(Source::Placeholder > Source::Estimate && Source::Estimate > Source::NotStated);
        assert!(!Source::Catalogue.uncertain() && Source::NotStated.uncertain());
    }

    /// Every check `analysis::verdicts` makes has a unit and the values behind its limit listed.
    #[test]
    fn every_check_of_the_verdicts_has_a_unit_and_its_limit_keys() {
        let source = include_str!("analysis/judge.rs");
        let made: Vec<&str> = source
            .split("at_most(\"")
            .chain(source.split("at_least(\""))
            .chain(source.split("check: \""))
            .skip(1)
            .filter_map(|s| s.split('"').next())
            .filter(|c| c.chars().all(|ch| ch.is_ascii_lowercase() || ch == '-') && !c.is_empty())
            .collect();
        assert!(made.len() > 30, "{made:?}");
        for check in made {
            assert!(UNITS.iter().any(|(c, _)| *c == check), "{check} has no unit");
            assert!(LIMIT_KEYS.iter().any(|(c, _)| *c == check), "{check} has no limit keys");
        }
    }
}
