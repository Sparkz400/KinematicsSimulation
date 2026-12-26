//! The catalogue's mechanics beyond the belts and belt axes: every maker's gearboxes and which motor each fits (by
//! the motor's frame for the Siemens geared motors, by its shaft for the gearboxes fitted through an adapter plate),
//! the motors' shafts, ball screws, electric cylinders, profile rail guides and linear motors, and the axes a screw, rack or linear motor
//! machine can be built from (`mech_axes`).

use super::{Parts, Row, number, rows, set, set_if_present, table, table_names, unknown, vendor_of, vendor_supply};
use crate::transmission::BallScrew;
use sim_core::{Config, ConfigError};
use std::collections::HashMap;

/// A gearbox row with its maker and series: the folder and the file name after `gearbox_` ("siemens", "nrk").
pub(super) struct Gearbox {
    pub maker: &'static str,
    pub series: &'static str,
    pub row: Row,
}

/// The gearbox tables, `<maker>/gearbox_<series>.csv` and `<maker>/worm_gearboxes.csv` (series `WORM`), as (maker, series,
/// path); Siemens' `gearbox_mass.csv` holds masses, not gearboxes.
fn gearbox_tables() -> impl Iterator<Item = (&'static str, &'static str, &'static str)> {
    table_names().filter_map(|name| {
        let (maker, file) = name.split_once('/')?;
        if file == "worm_gearboxes.csv" {
            return Some((maker, WORM, name));
        }
        let series = file.strip_prefix("gearbox_")?.strip_suffix(".csv")?;
        (series != "mass").then_some((maker, series, name))
    })
}

const WORM: &str = "worm";

pub(super) fn is_worm(g: &Gearbox) -> bool {
    g.series == WORM
}

/// Makes a rotary table's gear (`table.gear`) the worm of a row, at its printed efficiency: with the config's lead angle g the
/// friction angle on the flank is atan(tan g / eta) - g (`WormGear::efficiency` solved for it). A worm that locks itself,
/// 2 - 1 / eta <= 0, is refused: no gearbox of the simulator holds its load without the motor.
pub(super) fn apply_worm(cfg: &mut Config, name: &str, efficiency: f64) -> Result<(), ConfigError> {
    if efficiency <= 0.5 {
        return Err(super::elements::no_place("gearbox", name, format!("self-locking: efficiency = {efficiency}")));
    }
    if cfg.get("table.gear").is_err() {
        return Ok(());
    }
    cfg.set_text("table.gear = \"worm\"")?;
    let lead = cfg.positive("worm.lead_angle_deg")?.to_radians();
    let friction = (lead.tan() / efficiency).atan() - lead;
    set(cfg, "worm.friction_coefficient", friction.tan() * cfg.f64("worm.pressure_angle_deg")?.to_radians().cos())
}

/// The gearbox series a search can be limited to (`fitting`): each maker, then each of its tables as "maker-series".
pub fn gearbox_series() -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    for (maker, series, _) in gearbox_tables() {
        if !out.iter().any(|m| m == maker) {
            out.push(maker.to_string());
        }
        out.push(format!("{maker}-{series}"));
    }
    out
}

/// Every gearbox of the catalogue.
pub(super) fn all_gearboxes() -> Vec<Gearbox> {
    gearbox_tables()
        .flat_map(|(maker, series, name)| rows(table(name)).into_iter().map(move |row| Gearbox { maker, series, row }))
        .collect()
}

/// The name of a gearbox as `apply_gearbox` takes it: size, motor frame (or clamping hub, see the schema) and ratio.
pub(super) fn gearbox_name(r: &Row) -> String {
    format!("{}-{}-{}", r["size"], r["motor_frame"], r["ratio"])
}

/// A gearbox by name, "<size>-<frame>-<ratio>", with "-r" after it for the maker's reduced backlash option; and
/// whether that option is asked for.
pub(super) fn find_gearbox(name: &str) -> Option<(Gearbox, bool)> {
    let (base, reduced) = name.strip_suffix("-r").map_or((name, false), |base| (base, true));
    all_gearboxes().into_iter().find(|g| gearbox_name(&g.row) == base).map(|g| (g, reduced))
}

/// The shaft diameter of a motor in m (`shaft_row`).
pub fn motor_shaft_diameter(article: &str) -> Option<f64> {
    number(&shaft_row(article)?, "shaft_diameter_m")
}

/// A motor's shaft and the flange it comes out of.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotorShaft {
    pub diameter_m: f64,
    /// From the flange's face to the shaft's end.
    pub length_m: f64,
    /// The flange's edge, square.
    pub flange_m: f64,
}

/// `None` where the catalogue does not have all three.
pub fn motor_shaft(article: &str) -> Option<MotorShaft> {
    let row = shaft_row(article)?;
    let [diameter_m, length_m, flange_m] =
        ["shaft_diameter_m", "shaft_length_m", "flange_square_m"].map(|column| number(&row, column));
    Some(MotorShaft { diameter_m: diameter_m?, length_m: length_m?, flange_m: flange_m? })
}

/// The order number of the motor or the gearbox (`key`) that motor `id` of an unresolved config has from the catalogue, and
/// its maker's folder there: a motor's article, a gearbox's size ("PLN070").
pub fn part_and_maker(cfg: &Config, id: &str, key: &str) -> Option<(String, String)> {
    let parts = Parts::of(cfg).ok()?;
    let name = super::part_of(cfg, id, key, if key == "motor" { parts.motor } else { parts.gearbox });
    if name.is_empty() {
        return None;
    }
    if key == "motor" {
        let own = cfg.get(&format!("parts.{id}.motor_supply")).ok().and_then(|v| v.as_str());
        let maker = vendor_of(own.unwrap_or(parts.supply)).to_string();
        return Some((name, maker));
    }
    let (gearbox, _) = find_gearbox(&name)?;
    Some((gearbox.row["size"].to_string(), gearbox.maker.to_string()))
}

/// A motor's row of the `<maker>/motor_shafts.csv` tables: the one with the longest `part_number_prefix` the article starts
/// with; `None` where no table has it.
fn shaft_row(article: &str) -> Option<Row> {
    table_names()
        .filter(|name| name.ends_with("/motor_shafts.csv"))
        .flat_map(|name| rows(table(name)))
        .filter(|r| !r["part_number_prefix"].is_empty() && article.starts_with(r["part_number_prefix"]))
        .max_by_key(|r| r["part_number_prefix"].len())
}

/// Whether Siemens builds one of its gearboxes (`siemens/gearbox_*.csv`) onto a motor: the NRB, NRK and NLC onto the
/// 1FK2 and 1FT2 of the frame the row names (1FK2104 and 1FT2204 have frame "04"), the SP+ and TP+ (made by
/// WITTENSTEIN alpha) onto the 1FT2 only (the equipment manual, chapter 3.1: "Coaxial precision gearbox only for
/// 1FT2"). The geared motor is what Siemens sells; another frame or a 1FK2 with an SP+ it does not.
fn siemens_fits(article: &str, g: &Gearbox) -> bool {
    let precision = matches!(g.series, "sp" | "tp");
    article.get(3..4) == Some("2")
        && article.get(5..7) == Some(g.row["motor_frame"])
        && (!precision || article.starts_with("1FT2"))
}

/// The gearboxes that fit a motor, at every ratio, as (name, ratio). `series` picks them: "" every maker's; a maker's
/// folder ("wittenstein", "neugart") all its tables; "<maker>-<series>" one table, by its file name
/// (`wittenstein-sp` is `wittenstein/gearbox_sp.csv`, `neugart-ple`, `siemens-nrk`; any case); anything else a prefix of
/// the size, as the search took it before (`NRK`, `NRK070`, `SP+100MF`). A worm gearbox turns the axis through a right angle
/// and loses more than the others: it is picked by its series (`wittenstein-worm`) or size (`VH+050`) only.
///
/// Siemens' gearboxes fit as Siemens sells them (`siemens_fits`). Another maker's fit any motor whose shaft
/// (`motor_shaft_diameter`) the input's clamping hub takes, through the adapter plate the maker makes for the motor's
/// flange: a hub bore at least the shaft's (a smaller shaft takes a bushing). Of the bores a size and ratio comes with,
/// the smallest that takes the shaft (its inertia is the lowest). A motor whose shaft no table has gets none of them.
/// shortcut: the flange is taken to have an adapter plate (the makers list them for every common servo motor) and the
/// shaft's length is not checked; upgrade with the makers' motor-specific adapter lists, which need their configurators.
pub(super) fn fitting(article: &str, series: &str) -> Vec<(String, f64)> {
    let wanted = series.to_ascii_lowercase();
    let picked = |g: &Gearbox| {
        (!is_worm(g) && (series.is_empty() || wanted == g.maker))
            || wanted == format!("{}-{}", g.maker, g.series)
            || (!series.is_empty() && g.row["size"].starts_with(series))
    };
    let shaft = motor_shaft_diameter(article);
    let mut out = Vec::new();
    // Per maker, size and ratio of the adapter gearboxes: the smallest hub that takes the shaft, its place in `out`.
    let mut smallest: HashMap<(&str, &str, &str), (f64, usize)> = HashMap::new();
    for g in all_gearboxes().into_iter().filter(picked) {
        let Some(ratio) = number(&g.row, "ratio") else { continue };
        if g.maker == "siemens" {
            if siemens_fits(article, &g) {
                out.push((gearbox_name(&g.row), ratio));
            }
            continue;
        }
        let (Some(shaft), Some(hub)) = (shaft, number(&g.row, "clamping_hub_diameter_m")) else { continue };
        if hub + 1e-9 < shaft {
            continue;
        }
        let key = (g.maker, g.row["size"], g.row["ratio"]);
        match smallest.get(&key) {
            Some(&(best, at)) if hub < best => {
                out[at] = (gearbox_name(&g.row), ratio);
                smallest.insert(key, (hub, at));
            }
            Some(_) => {}
            None => {
                smallest.insert(key, (hub, out.len()));
                out.push((gearbox_name(&g.row), ratio));
            }
        }
    }
    out
}

/// The mass of a gearbox in kg from its own row, where the table has one (the other makers'; Siemens' are in
/// `gearbox_mass.csv`).
pub(super) fn own_mass(name: &str) -> Option<f64> {
    find_gearbox(name).and_then(|(g, _)| number(&g.row, "mass_kg"))
}

/// The tables of a part class over every maker: `<maker>/<file>` for the given file name.
fn rows_of(file: &str) -> Vec<Row> {
    table_names().filter(|name| name.ends_with(&format!("/{file}"))).flat_map(|name| rows(table(name))).collect()
}

/// The linear motors a supply runs (`SUPPLIES`): the Siemens 1FN3 on "s120" (their Motor Modules), another maker's on
/// its supply, at the supply's line voltage where the row names one.
fn linear_rows(supply: &str) -> Vec<Row> {
    let (maker, line) = match (supply, vendor_supply(supply)) {
        ("s120", _) => ("siemens", None),
        (_, Some((maker, line))) => (maker, Some(line)),
        _ => return Vec::new(),
    };
    table_names()
        .filter(|name| name.split_once('/').is_some_and(|(m, file)| m == maker && file.starts_with("linear_motors_")))
        .flat_map(|name| rows(table(name)))
        .filter(|r| line.is_none() || number(r, "line_voltage_v").is_none_or(|v| Some(v) == line))
        .collect()
}

/// A linear motor of a supply by part number (`linear_rows`).
pub(super) fn linear_motor_row(article: &str, supply: &str) -> Option<Row> {
    linear_rows(supply).into_iter().find(|r| r["part_number"] == article)
}

/// The part numbers of the linear motors a supply runs (`linear_rows`) that have a coil mass, force constant, forces
/// and currents: what a linear motor machine's search tries in place of rotary motors.
pub fn linear_motor_articles_for(supply: &str) -> Vec<&'static str> {
    let complete = |r: &Row| {
        [
            "coil_mass_kg",
            "continuous_force_n",
            "continuous_current_a",
            "peak_force_n",
            "peak_current_a",
            "max_speed_m_s",
        ]
        .iter()
        .all(|c| number(r, c).is_some())
    };
    linear_rows(supply).into_iter().filter(complete).map(|r| r["part_number"]).collect()
}

/// Whether a config is a linear motor machine: it has `[linear_motor]` (a linear motor axis).
pub fn is_linear_motor(cfg: &Config) -> bool {
    cfg.get("linear_motor.attraction_force_n").is_ok()
}

/// The tables of a config with the same keys as one of its tables, e.g. those with `lead_m` and `root_diameter_m`:
/// `[screw]` of a screw axis, `[screw_z]` of a machine file.
pub(super) fn tables_with(cfg: &Config, keys: &[&str]) -> Vec<String> {
    let mut found: HashMap<String, usize> = HashMap::new();
    for (path, _) in cfg.leaves() {
        if let Some((table, key)) = path.split_once('.')
            && !key.contains('.')
            && keys.contains(&key)
        {
            *found.entry(table.to_string()).or_default() += 1;
        }
    }
    let mut out: Vec<String> = found.into_iter().filter(|(_, n)| *n == keys.len()).map(|(t, _)| t).collect();
    out.sort();
    out
}

fn screw_tables(cfg: &Config) -> Vec<String> {
    tables_with(cfg, &["lead_m", "root_diameter_m", "dynamic_load_rating_n"])
}

/// The carriages a guide set has when the config does not say (`guide_carriages`): two rails with two carriages each, the
/// layout every shipped screw, rack and linear motor config states.
pub const GUIDE_CARRIAGES: f64 = 4.0;

/// The tables a machine's guide friction is in, with its sliding and breakaway levels, of which `apply_guides` takes the
/// first the config has: a gantry's or one-axis machine's X guide (LuGre), each carriage's guide of a linear delta, a slide.
pub(super) const GUIDE_FRICTION: [(&str, [&str; 2]); 3] = [
    ("friction_x", ["coulomb_n", "stiction_n"]),
    ("friction", ["coulomb_n", "stiction_n"]),
    ("slide", ["friction_coulomb_n", "friction_breakaway_n"]),
];

/// The carriages of a config's guide set: `ratings.guide_carriages`, else `GUIDE_CARRIAGES`. A value that is not a whole
/// number of at least 1 is refused.
pub fn guide_carriages(cfg: &Config) -> Result<f64, ConfigError> {
    const KEY: &str = "ratings.guide_carriages";
    if cfg.get(KEY).is_err() {
        return Ok(GUIDE_CARRIAGES);
    }
    let n = cfg.f64(KEY)?;
    if n >= 1.0 && n.fract() == 0.0 { Ok(n) } else { Err(ConfigError::Invalid(KEY.into())) }
}

/// The static safety factor a guide set's highest load is held to, C0 / P: HIWIN's catalogue asks 1.0 to 3.5 for
/// normal loading and 2.0 to 5.0 with vibration or impact [estimate: the middle of normal loading].
pub const GUIDE_STATIC_SAFETY: f64 = 2.0;

/// The distance a guide's dynamic load rating C is given for when `guide_life_km` takes it: 50 km (the formula
/// L10 = (C / P)^3 50 km). A rating for 100 km is 2^(1/3) times smaller.
const GUIDE_RATING_DISTANCE_M: f64 = 50e3;

pub(super) fn screw_row(name: &str) -> Option<Row> {
    rows_of("ball_screws.csv").into_iter().find(|r| r["part_number"] == name)
}

pub(super) fn cylinder_row(name: &str) -> Option<Row> {
    rows_of("electric_cylinders.csv").into_iter().find(|r| r["part_number"] == name)
}

/// The weight of an electric cylinder without its motor at a config's stroke, kg.
pub(super) fn cylinder_weight(cfg: &Config, r: &Row) -> Option<f64> {
    Some(number(r, "mass_at_zero_stroke_kg")? + number(r, "mass_per_stroke_kg_m")? * stroke(cfg))
}

/// An electric cylinder as the ball screw of a slide (`[screw]`, `[slide]`): its lead and screw, its efficiency at the
/// largest force F and torque M, F lead / (2 pi M), and its piston on the carriage. The maker's largest force and speed stand
/// behind the screw's static load and critical speed, whose checks then hold the cylinder to them. The core diameter is that of
/// a steel shaft of the printed inertia per metre of stroke, less the piston's share [estimate]; the life rating and the
/// stiffness of the nut are printed nowhere and stay the config's.
/// A stroke or an acceleration the cylinder does not have is refused, and so is a lead screw that locks itself.
fn apply_cylinder(cfg: &mut Config, r: &Row) -> Result<(), ConfigError> {
    let name = r["part_number"];
    let need = |column: &str| number(r, column).ok_or_else(|| unknown("axis", name));
    let refuse = |why: String| super::elements::no_place("axis", name, why);
    if let Some(key) =
        ["screw.lead_m", "slide.stroke_m", "mass.carriage_kg"].into_iter().find(|key| cfg.get(key).is_err())
    {
        return Err(refuse(key.into()));
    }
    let (travel, least, most) = (cfg.positive("slide.stroke_m")?, need("stroke_min_m")?, need("stroke_max_m")?);
    if !(least - 1e-9..=most + 1e-9).contains(&travel) {
        return Err(refuse(format!("slide.stroke_m = {travel}, {least} ... {most}")));
    }
    let (acceleration, highest) = (axis_limits(cfg, None).1, need("max_acceleration_m_s2")?);
    if acceleration > highest + 1e-9 {
        return Err(refuse(format!("max_acceleration_m_s2 = {acceleration}, {highest}")));
    }
    let (lead, nominal, force) = (need("lead_m")?, need("screw_diameter_m")?, need("max_force_n")?);
    let arm = lead / std::f64::consts::TAU;
    let efficiency = force * arm / need("max_input_torque_nm")?;
    if r["screw"] == "lead" && efficiency <= 0.5 {
        return Err(refuse(format!("self-locking: efficiency = {efficiency:.2}")));
    }
    let moved = need("moved_mass_per_stroke_kg_m")?;
    let turning = (need("inertia_per_stroke_kgm2_m")? - moved * arm * arm).max(0.0);
    let core = (32.0 * turning / (std::f64::consts::PI * crate::transmission::STEEL_DENSITY)).powf(0.25).min(nominal);
    // As `WormGear`: the friction angle that gives the efficiency at this lead angle (effects.screw_lead_efficiency).
    let lead_angle = (lead / (std::f64::consts::PI * nominal)).atan();
    let friction = ((lead_angle.tan() / efficiency).atan() - lead_angle).tan();
    // As long as the travel, or longer until the shaft has the printed inertia at this stroke, J0 + JH s, less the piston's.
    let piston = need("moved_mass_at_zero_stroke_kg")? + moved * travel;
    let printed = need("inertia_at_zero_stroke_kgm2")? + need("inertia_per_stroke_kgm2_m")? * travel;
    let per_metre = std::f64::consts::PI * crate::transmission::STEEL_DENSITY * nominal.powi(4) / 32.0;
    let length = travel.max((printed - piston * arm * arm) / per_metre);
    let load = force * cfg.positive("screw.static_safety_factor")?;
    for (key, value) in [
        ("lead_m", lead),
        ("nominal_diameter_m", nominal),
        ("root_diameter_m", core),
        ("length_m", length),
        ("efficiency", efficiency),
        ("static_load_rating_n", load),
        ("preload_n", 0.0),
        ("max_dn", 0.0),
    ] {
        set(cfg, &format!("screw.{key}"), super::in_unit(value, 1.0))?;
    }
    set_if_present(cfg, "screw.friction_coefficient", friction)?;
    set(cfg, "mass.carriage_kg", cfg.positive("mass.carriage_kg")? + piston)?;
    // The speed of the longest stroke where the maker lets it fall with the stroke.
    let speed = number(r, "max_speed_longest_stroke_m_s").map_or_else(|| need("max_speed_m_s"), Ok)?;
    let critical = BallScrew::from_config(cfg)?.critical_speed_rpm();
    set(cfg, "screw.critical_speed_factor", speed / lead * 60.0 / critical)
}

/// What a mechanical axis by name leaves to estimates (`estimate-<name>`).
pub(super) fn estimated_axis_data(name: &str) -> Vec<&'static str> {
    if cylinder_row(name).is_some() { vec!["cylinder-screw"] } else { Vec::new() }
}

/// A guide set by name, "<part_number>x<carriages>" (e.g. "HGH25CAx4"): the row and the number of carriages.
pub(super) fn guide_set(name: &str) -> Option<(Row, f64)> {
    let (part, count) = name.rsplit_once('x')?;
    let count: f64 = count.parse().ok().filter(|n: &f64| *n >= 1.0 && n.fract() == 0.0)?;
    Some((rows_of("linear_guides.csv").into_iter().find(|r| r["part_number"] == part)?, count))
}

/// A guide's dynamic load rating for 50 km: the printed C converted from the distance the maker gives it for, by the
/// cube root of the distances (the life goes with C cubed). `None` without both.
fn guide_rating_50km(r: &Row) -> Option<f64> {
    Some(
        number(r, "dynamic_load_rating_n")?
            * (number(r, "dynamic_load_rating_distance_m")? / GUIDE_RATING_DISTANCE_M).cbrt(),
    )
}

/// Puts a ball screw into each screw table of a config (`screw_tables`): lead, nominal and root diameter, the load
/// ratings, and where the row has them the nut's stiffness, preload, efficiency and the d n its ball return takes.
/// Length and mounting stay the config's; a screw longer than the maker makes is refused.
fn apply_screw(cfg: &mut Config, r: &Row) -> Result<(), ConfigError> {
    let name = r["part_number"];
    let need = |column: &str| number(r, column).ok_or_else(|| unknown("axis", name));
    let tables = screw_tables(cfg);
    if tables.is_empty() {
        return Err(ConfigError::Invalid("parts.axis (the machine has no ball screw)".into()));
    }
    for t in tables {
        if number(r, "max_length_m").is_some_and(|max| cfg.f64(&format!("{t}.length_m")).is_ok_and(|l| l > max)) {
            return Err(ConfigError::Invalid(format!("{t}.length_m")));
        }
        let own = |key: &str| cfg.f64(&format!("{t}.{key}")).ok().filter(|v| *v > 0.0);
        let share = own("preload_n").zip(own("dynamic_load_rating_n")).map(|(p, c)| p / c);
        for (key, column) in [
            ("lead_m", "lead_m"),
            ("nominal_diameter_m", "nominal_diameter_m"),
            ("root_diameter_m", "root_diameter_m"),
            ("dynamic_load_rating_n", "dynamic_load_rating_n"),
            ("static_load_rating_n", "static_load_rating_n"),
        ] {
            set(cfg, &format!("{t}.{key}"), need(column)?)?;
        }
        let (stiffness, preload) = (number(r, "axial_stiffness_n_m"), number(r, "preload_n"));
        if let (Some(k), Some(at)) = (stiffness, preload) {
            // The preload is the design's choice, as a share of C: the named nut has the config's share, up to the
            // preload its stiffness is printed at.
            let p = share.map_or(at, |s| (s * need("dynamic_load_rating_n").unwrap_or(0.0)).min(at));
            let k = if p < 0.999 * at { 0.8 * k * (p / at).cbrt() } else { k };
            set_if_present(cfg, &format!("{t}.nut_stiffness_n_m"), k)?;
            set_if_present(cfg, &format!("{t}.preload_n"), p)?;
        } else if let Some(k) = stiffness {
            set_if_present(cfg, &format!("{t}.nut_stiffness_n_m"), k)?;
        }
        for (key, column) in [("efficiency", "efficiency"), ("max_dn", "max_dn")] {
            if let Some(value) = number(r, column) {
                set_if_present(cfg, &format!("{t}.{key}"), value)?;
            }
        }
    }
    Ok(())
}

/// Puts a guide set into a config's ratings: `guide_dynamic_load_rating_n` the carriages' C (for 50 km) together, and
/// `guide_max_load_n` their C0 together over `GUIDE_STATIC_SAFETY`, each where the config rates it. A config that rates
/// neither is refused: the guide would change nothing it judges.
/// The load is taken to share equally between the carriages. The carriages' mass (per carriage times `count`) takes the
/// place of the config's guide carriages in the moved mass `mass.carriage_kg`, and their seals' drag that of the config's
/// in the guide's friction levels (`GUIDE_FRICTION`: Coulomb and breakaway, as the seals drag at any speed): the share of
/// the config's own carriages is `mass.guide_carriages_kg` and `<friction table>.seal_drag_n`, absent = 0 (the config's
/// numbers hold no guide carriages, and the named ones are added). Each only where the config has the key it changes and
/// the row the column; the share keys, where the config has them, then hold the named carriages'.
fn apply_guides(cfg: &mut Config, r: &Row, count: f64) -> Result<(), ConfigError> {
    let name = r["part_number"];
    let dynamic = guide_rating_50km(r).ok_or_else(|| unknown("axis", name))?;
    let stat = number(r, "static_load_rating_n").ok_or_else(|| unknown("axis", name))?;
    if !rates_guides(cfg) {
        return Err(ConfigError::Invalid("parts.axis (the config rates no guides)".into()));
    }
    fn swap(cfg: &mut Config, share: &str, targets: &[String], new: f64) -> Result<(), ConfigError> {
        let old = cfg.f64(share).unwrap_or(0.0);
        for key in targets {
            if let Ok(value) = cfg.f64(key) {
                set(cfg, key, value - old + new)?;
            }
        }
        set_if_present(cfg, share, new)
    }
    if let Some(each) = number(r, "carriage_mass_kg") {
        swap(cfg, "mass.guide_carriages_kg", &["mass.carriage_kg".into()], count * each)?;
    }
    if let (Some(each), Some((table, levels))) =
        (number(r, "seal_drag_n"), GUIDE_FRICTION.iter().find(|(t, l)| cfg.get(&format!("{t}.{}", l[0])).is_ok()))
    {
        let targets: Vec<String> = levels.iter().map(|l| format!("{table}.{l}")).collect();
        swap(cfg, &format!("{table}.seal_drag_n"), &targets, count * each)?;
    }
    // Every set of the catalogue runs on balls (their C is made one for 50 km above).
    if cfg.get("ratings.guide_rollers").is_ok() {
        cfg.set("ratings.guide_rollers", false.into())?;
    }
    set_if_present(cfg, "ratings.guide_dynamic_load_rating_n", count * dynamic)?;
    set_if_present(cfg, "ratings.guide_max_load_n", count * stat / GUIDE_STATIC_SAFETY)
}

fn rates_guides(cfg: &Config) -> bool {
    cfg.get("ratings.guide_dynamic_load_rating_n").is_ok() || cfg.get("ratings.guide_max_load_n").is_ok()
}

/// Puts a mechanical axis into a config: its parts by name, joined by "+": ball screws (`ball_screws.csv`, part
/// number) and guide sets ("<part number>x<carriages>" of `linear_guides.csv`); or one electric cylinder. `None` where a part
/// is in no table.
pub(super) fn apply_mech_axis(cfg: &mut Config, name: &str) -> Option<Result<(), ConfigError>> {
    if let Some(cylinder) = cylinder_row(name) {
        return Some(apply_cylinder(cfg, &cylinder));
    }
    let mut screws = Vec::new();
    let mut guides = Vec::new();
    for part in name.split('+') {
        if let Some(s) = screw_row(part) {
            screws.push(s);
        } else {
            guides.push(guide_set(part)?);
        }
    }
    let mut apply = || -> Result<(), ConfigError> {
        for s in &screws {
            apply_screw(cfg, s)?;
        }
        for (g, count) in &guides {
            apply_guides(cfg, g, *count)?;
        }
        Ok(())
    };
    Some(apply())
}

/// The parts a mechanical axis's name (`apply_mech_axis`) buys, by part number with how many: each screw once, each
/// guide's carriages, an electric cylinder. `None` for another name.
pub(super) fn mech_axis_parts(name: &str) -> Option<Vec<(String, f64)>> {
    let piece = |part: &str| match screw_row(part).or_else(|| cylinder_row(part)) {
        Some(_) => Some((part.to_string(), 1.0)),
        None => guide_set(part).map(|(row, count)| (row["part_number"].to_string(), count)),
    };
    name.split('+').map(piece).collect()
}

/// The highest speed and acceleration a config's axes allow ([axis.<id>]): of the axis `id` where it has one, else of
/// all of them.
fn axis_limits(cfg: &Config, id: Option<&str>) -> (f64, f64) {
    let get = |key: &str| {
        let own = id.and_then(|id| cfg.f64(&format!("axis.{id}.{key}")).ok());
        own.unwrap_or_else(|| {
            cfg.leaves()
                .into_iter()
                .filter(|(p, _)| p.starts_with("axis.") && p.ends_with(&format!(".{key}")))
                .filter_map(|(_, v)| v.as_float())
                .fold(0.0, f64::max)
        })
    };
    (get("max_velocity_m_s"), get("max_acceleration_m_s2"))
}

/// Why a ball screw cannot carry a config's axis by its catalogue numbers alone, "" where it can: at the axis's highest
/// speed it would turn above `critical_speed_factor` times its critical speed or above the d n its nut takes
/// (`axis-speed`); the force to accelerate carriage and payload at the axis's highest acceleration (and to lift them
/// on an inclined axis) is above its static rating over `static_safety_factor` (`axis-payload`); or it is longer than
/// the maker makes it (`axis-stroke`). "config" where the screw does not make a valid `[screw]`.
fn screw_refusal(cfg: &Config, r: &Row) -> &'static str {
    let mut with = cfg.clone();
    if let Err(e) = apply_screw(&mut with, r) {
        return if e.key() == "error-config-invalid" { "axis-stroke" } else { "config" };
    }
    let mass = with.f64("mass.carriage_kg").unwrap_or(0.0) + with.f64("mass.payload_kg").unwrap_or(0.0);
    let lift = with.f64("slide.incline_deg").unwrap_or(0.0).to_radians().sin().abs() * 9.81;
    for t in screw_tables(&with) {
        // `BallScrew` reads `[screw]`: the config with this table copied there.
        let shell = with.to_text().ok().and_then(|text| text.parse::<toml::Table>().ok()).and_then(|mut all| {
            let own = all.get(&t)?.clone();
            all.insert("screw".into(), own);
            Config::parse(&toml::to_string(&all).ok()?).ok()
        });
        let Some(Ok(screw)) = shell.map(|c| BallScrew::from_config(&c)) else { return "config" };
        let (speed, acceleration) = axis_limits(&with, t.strip_prefix("screw_"));
        let rpm = speed / screw.lead * 60.0;
        if rpm > screw.allowed_speed_rpm() || (screw.max_dn > 0.0 && screw.nominal_diameter * 1e3 * rpm > screw.max_dn)
        {
            return "axis-speed";
        }
        if mass * (acceleration + lift) > screw.static_rating / screw.static_safety {
            return "axis-payload";
        }
    }
    ""
}

/// Why a guide set cannot carry a config's machine by its catalogue numbers alone: the weight of carriage and payload
/// and the linear motor's magnetic attraction (where there is one) above its C0 over `GUIDE_STATIC_SAFETY`
/// (`axis-payload`); "" where it can.
fn guide_refusal(cfg: &Config, r: &Row, count: f64) -> &'static str {
    let mass = cfg.f64("mass.carriage_kg").unwrap_or(0.0) + cfg.f64("mass.payload_kg").unwrap_or(0.0);
    let load = mass * 9.81 + cfg.f64("linear_motor.attraction_force_n").unwrap_or(0.0);
    match number(r, "static_load_rating_n") {
        Some(c0) if load <= count * c0 / GUIDE_STATIC_SAFETY => "",
        _ => "axis-payload",
    }
}

/// The stroke of a config's machine for the weights of rails and magnet tracks: `slide.stroke_m`, else the longest
/// screw.
fn stroke(cfg: &Config) -> f64 {
    cfg.f64("slide.stroke_m").unwrap_or_else(|_| {
        screw_tables(cfg).iter().filter_map(|t| cfg.f64(&format!("{t}.length_m")).ok()).fold(0.0, f64::max)
    })
}

/// The installed weight of a ball screw at a config's lengths, kg: shaft and nut. A shaft whose mass per metre the
/// maker does not print is a steel cylinder of its nominal diameter, as `BallScrew::inertia` takes it.
pub(super) fn screw_weight(cfg: &Config, r: &Row) -> f64 {
    let per_m = number(r, "mass_per_length_kg_m").unwrap_or_else(|| {
        let d = number(r, "nominal_diameter_m").unwrap_or(0.0);
        crate::transmission::STEEL_DENSITY * std::f64::consts::PI * d * d / 4.0
    });
    let length: f64 = screw_tables(cfg).iter().filter_map(|t| cfg.f64(&format!("{t}.length_m")).ok()).sum();
    per_m * length + number(r, "nut_mass_kg").unwrap_or(0.0)
}

/// The installed weight of a guide set, kg: the carriages and two rails as long as `ratings.guide_rail_length_m`, else as
/// the stroke and two carriages.
pub(super) fn guide_weight(cfg: &Config, r: &Row, count: f64) -> f64 {
    let rail = cfg
        .f64("ratings.guide_rail_length_m")
        .unwrap_or_else(|_| stroke(cfg) + 2.0 * number(r, "carriage_length_m").unwrap_or(0.0));
    count * number(r, "carriage_mass_kg").unwrap_or(0.0) + 2.0 * rail * number(r, "rail_mass_kg_m").unwrap_or(0.0)
}

/// The weight of a linear motor's magnet track at a config's stroke, kg: the stroke and the coil's length of track.
pub fn magnet_track_weight(cfg: &Config, article: &str, supply: &str) -> f64 {
    linear_motor_row(article, supply).map_or(0.0, |r| {
        let length = stroke(cfg) + number(&r, "coil_length_m").unwrap_or(0.0);
        number(&r, "magnet_track_mass_kg_m").unwrap_or(0.0) * length
    })
}

/// How many guide sizes of a series and carriage type the axis search tries: the smallest that carry the machine by
/// their static rating and the next one up (a bigger one only adds weight unless the cycle's life needs it).
const GUIDE_SIZES_TRIED: usize = 2;

/// The mechanical axes of the catalogue a config's machine can be built from, as (name for `parts.axis`, why it is
/// refused, "" where it is not; installed weight in kg): for a machine with ball screws every catalogue screw
/// (`screw_refusal`), and where the config rates guides (a screw, rack or linear motor machine with
/// `ratings.guide_*`) with each guide set (`guide_carriages` carriages; per series and carriage type the
/// `GUIDE_SIZES_TRIED` smallest that pass `guide_refusal`). A screw refused is listed once on its own. Empty for a
/// machine of another kind. A linear motor machine's motors are the linear motors (`linear_motor_articles_for`).
pub fn mech_axes(cfg: &Config) -> Vec<(String, &'static str, f64)> {
    let screws: Vec<Row> = if screw_tables(cfg).is_empty() { Vec::new() } else { rows_of("ball_screws.csv") };
    let mech = !screws.is_empty() || is_linear_motor(cfg) || !tables_with(cfg, &["module_m", "teeth"]).is_empty();
    let mut guides: Vec<(String, f64)> = Vec::new();
    // (A config with an invalid carriage count is refused by `resolve`, so every candidate on it is: no guide is offered.)
    if let (true, Ok(carriages)) = (mech && rates_guides(cfg), guide_carriages(cfg)) {
        let mut all: Vec<Row> = rows_of("linear_guides.csv")
            .into_iter()
            .filter(|r| guide_rating_50km(r).is_some() && guide_refusal(cfg, r, carriages).is_empty())
            .collect();
        all.sort_by(|a, b| number(a, "static_load_rating_n").partial_cmp(&number(b, "static_load_rating_n")).unwrap());
        let mut tried: HashMap<(&str, &str), usize> = HashMap::new();
        for r in &all {
            let n = tried
                .entry((r.get("series").copied().unwrap_or(""), r.get("carriage_type").copied().unwrap_or("")))
                .or_default();
            if *n < GUIDE_SIZES_TRIED {
                *n += 1;
                guides.push((format!("{}x{}", r["part_number"], carriages), guide_weight(cfg, r, carriages)));
            }
        }
    }
    let mut out = Vec::new();
    for s in &screws {
        let (name, reason) = (s["part_number"].to_string(), screw_refusal(cfg, s));
        let weight = screw_weight(cfg, s);
        if !reason.is_empty() || guides.is_empty() {
            out.push((name, reason, weight));
            continue;
        }
        out.extend(guides.iter().map(|(g, w)| (format!("{name}+{g}"), "", weight + w)));
    }
    if screws.is_empty() {
        out.extend(guides.into_iter().map(|(g, w)| (g, "", w)));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn row(cells: &[(&'static str, &'static str)]) -> Row {
        Box::leak(Box::new(cells.iter().copied().collect::<HashMap<_, _>>()))
    }

    fn rated() -> Config {
        Config::parse("format_version = 1\n[ratings]\nguide_max_load_n = 1.0\nguide_dynamic_load_rating_n = 1.0\n")
            .unwrap()
    }

    /// A guide row with an empty cell gives "not available" for the figure that needs it, and no other figure: an empty C
    /// (or a C without the distance it is for) is no rating, so there is no life and no set; an empty C0 leaves the set
    /// without a static rating (the search refuses it); an empty seal drag or mass leaves the config's own friction and
    /// carriage mass alone, never zero.
    #[test]
    fn an_empty_cell_of_a_guide_row_is_not_available_never_zero_or_unlimited() {
        let full = [
            ("part_number", "T1"),
            ("dynamic_load_rating_n", "30000"),
            ("dynamic_load_rating_distance_m", "100000"),
            ("static_load_rating_n", "40000"),
        ];
        // 30000 N for 100 km is 30000 x 2^(1/3) for 50 km.
        assert!((guide_rating_50km(&row(&full)).unwrap() - 30000.0 * 2.0_f64.cbrt()).abs() < 1e-9);
        for empty in ["dynamic_load_rating_n", "dynamic_load_rating_distance_m", "static_load_rating_n"] {
            let cells: Vec<_> = full.iter().copied().map(|(k, v)| if k == empty { (k, "") } else { (k, v) }).collect();
            let r = row(&cells);
            let mut cfg = rated();
            assert!(apply_guides(&mut cfg, &r, 4.0).is_err(), "{empty}");
            assert_eq!(cfg.f64("ratings.guide_dynamic_load_rating_n").unwrap(), 1.0, "{empty}");
            assert_eq!(cfg.f64("ratings.guide_max_load_n").unwrap(), 1.0, "{empty}");
        }
        assert!(guide_rating_50km(&row(&[("part_number", "T1"), ("dynamic_load_rating_n", "30000")])).is_none());
        // No seal drag and no mass in the row: the config's friction and carriage mass are not touched.
        let mut cfg = Config::parse(
            "format_version = 1\n[ratings]\nguide_max_load_n = 1.0\nguide_dynamic_load_rating_n = 1.0\n\
             [mass]\ncarriage_kg = 4.0\n[friction_x]\ncoulomb_n = 15.0\nstiction_n = 20.0\n",
        )
        .unwrap();
        apply_guides(&mut cfg, &row(&full), 4.0).unwrap();
        assert_eq!(cfg.f64("mass.carriage_kg").unwrap(), 4.0);
        assert_eq!(cfg.f64("friction_x.coulomb_n").unwrap(), 15.0);
        assert_eq!(cfg.f64("friction_x.stiction_n").unwrap(), 20.0);
        assert!(
            (cfg.f64("ratings.guide_dynamic_load_rating_n").unwrap() - 4.0 * 30000.0 * 2.0_f64.cbrt()).abs() < 1e-6
        );
        assert_eq!(cfg.f64("ratings.guide_max_load_n").unwrap(), 4.0 * 40000.0 / GUIDE_STATIC_SAFETY);
    }
}
