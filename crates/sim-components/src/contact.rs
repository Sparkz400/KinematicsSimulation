//! `contact`: how fast the tool may hit a person, by body region, along the cycle: the transient contact of ISO/TS 15066 (since
//! 2025 in ISO 10218-2). Two bodies meet, the region with its mass m_H on its spring k and the machine with m_R; all of the
//! relative motion's energy goes into the spring, so that
//!
//! ```text
//! F^2 / (2 k) = mu v^2 / 2      v = F / sqrt(mu k)      1 / mu = 1 / m_H + 1 / m_R
//! ```
//!
//! with F the least of the force the region may take and its pressure times the area that touches it. m_R is what the tool
//! point weighs in the direction it moves, 1 / (u^T L^-1 u) with the machine's inertia L in tool space at the pose (its motors'
//! rotors too, as they are geared to it), or M / 2 + m_L.

use crate::finding::{Finding, Findings};
use crate::report::Plot;
use crate::{practice, stop};
use sim_core::{Config, ConfigError, Machine, MachineEntry};

/// A body region as the table has it: the quasi-static force (N) and the least pressure of its points (N/cm^2), its spring
/// constant (N/mm) and its effective mass (kg).
///
/// Force and pressure: DGUV-Information FB HM-080 "Collaborative robot systems", issue 08/2017, table A.2, whose note 4 says that
/// ISO/TS 15066 has the same. Spring constant and mass: arXiv 2311.13814, table 1, which quotes ISO/TS 15066.
const REGIONS: [(&str, f64, f64, f64, f64); 10] = [
    ("neck", 150.0, 140.0, 50.0, 1.2),
    ("back-shoulders", 210.0, 160.0, 35.0, 40.0),
    ("chest", 140.0, 120.0, 25.0, 40.0),
    ("abdomen", 110.0, 140.0, 10.0, 40.0),
    ("pelvis", 180.0, 210.0, 25.0, 40.0),
    ("upper-arm", 150.0, 190.0, 30.0, 3.0),
    ("lower-arm", 160.0, 180.0, 40.0, 2.0),
    ("hand", 140.0, 190.0, 75.0, 0.6),
    ("thigh", 220.0, 220.0, 50.0, 75.0),
    ("lower-leg", 130.0, 210.0, 60.0, 75.0),
];

/// How much more a transient contact may ask than a quasi-static one, force and pressure alike: the same table A.2, for every
/// region but skull, forehead and face, for which it gives none.
const TRANSIENT: f64 = 2.0;

#[derive(Debug, Clone, PartialEq)]
pub struct Region {
    pub name: String,
    /// What a transient contact may ask of it: N, and Pa where it is known.
    pub force: f64,
    pub pressure: Option<f64>,
    pub stiffness: f64,
    pub mass: f64,
}

impl Region {
    fn known(name: &str) -> Option<Self> {
        let (name, force, pressure, stiffness, mass) = REGIONS.into_iter().find(|r| r.0 == name)?;
        let (force, pressure) = (TRANSIENT * force, Some(TRANSIENT * pressure * 1e4));
        Some(Self { name: name.into(), force, pressure, stiffness: stiffness * 1e3, mass })
    }

    /// The speed at which a machine that weighs `moving` kg asks of it all it may take over `area` m^2 (0: not known).
    pub fn permitted_speed(&self, moving: f64, area: f64) -> f64 {
        let pressed = self.pressure.filter(|_| area > 0.0).map_or(f64::INFINITY, |p| p * area);
        let reduced = 1.0 / (1.0 / self.mass + 1.0 / moving);
        self.force.min(pressed) / (reduced * self.stiffness).sqrt()
    }
}

/// The regions of `[[body_contact.region]]`: a name of the table with the values the config gives in place of its own, or another
/// name with all of its own but the pressure; every region of the table where the config lists none.
pub fn regions(cfg: &Config) -> Result<Vec<Region>, ConfigError> {
    let Ok(list) = cfg.array("body_contact.region") else {
        return Ok(REGIONS.iter().filter_map(|r| Region::known(r.0)).collect());
    };
    let read = |(i, row): (usize, &toml::Value)| {
        let at = |key: &str| ConfigError::Invalid(format!("body_contact.region[{i}].{key}"));
        let table = row.as_table().ok_or_else(|| at("name"))?;
        let name = row.get("name").and_then(|n| n.as_str()).ok_or_else(|| at("name"))?;
        let keys = ["name", "force_n", "pressure_pa", "stiffness_n_m", "mass_kg"];
        if let Some(other) = table.keys().find(|k| !keys.contains(&k.as_str())) {
            return Err(at(other));
        }
        let known = Region::known(name);
        let of = |key: &str, own: Option<f64>| match row.get(key) {
            None => Ok(own),
            Some(v) => crate::line::number(v).filter(|v| *v > 0.0).map(Some).ok_or_else(|| at(key)),
        };
        let must =
            |key: &str, own: Option<f64>| of(key, own)?.ok_or_else(|| ConfigError::Missing(at(key).detail().into()));
        Ok(Region {
            name: name.into(),
            force: must("force_n", known.as_ref().map(|r| r.force))?,
            pressure: of("pressure_pa", known.as_ref().and_then(|r| r.pressure))?,
            stiffness: must("stiffness_n_m", known.as_ref().map(|r| r.stiffness))?,
            mass: must("mass_kg", known.as_ref().map(|r| r.mass))?,
        })
    };
    list.iter().enumerate().map(read).collect()
}

/// What the tool point of `machine` at `pose` weighs in the direction of `along` (per axis, zero on the turning ones), kg:
/// 1 / (u^T L^-1 u), L from the energy the machine has at one unit of speed on each axis and on each two.
pub fn effective_mass(machine: &dyn Machine, pose: &[f64], along: &[f64]) -> Option<f64> {
    let n = pose.len();
    let (mut rest, mut torque) = (Vec::new(), vec![0.0; machine.motors().len()]);
    machine.equilibrium(pose, &mut rest, &mut torque);
    let still = machine.energy(&rest);
    let energy = |on: &[usize]| {
        let (mut state, mut speed) = (rest.clone(), vec![0.0; n]);
        on.iter().for_each(|i| speed[*i] = 1.0);
        machine.set_tool_velocity(&mut state, &speed);
        machine.energy(&state) - still
    };
    let own: Vec<f64> = (0..n).map(|i| energy(&[i])).collect();
    let mut inertia = vec![0.0; n * n];
    for i in 0..n {
        inertia[i * n + i] = 2.0 * own[i];
        for j in 0..i {
            let both = energy(&[i, j]) - own[i] - own[j];
            (inertia[i * n + j], inertia[j * n + i]) = (both, both);
        }
    }
    let length = along.iter().map(|v| v * v).sum::<f64>().sqrt();
    let u: Vec<f64> = along.iter().map(|v| v / length).collect();
    let gives = crate::chain::solve(&inertia, &u)?;
    Some(1.0 / u.iter().zip(&gives).map(|(a, b)| a * b).sum::<f64>()).filter(|m| m.is_finite() && *m > 0.0)
}

/// One region over the pass.
struct Watched {
    region: Region,
    /// The speed and what was permitted where they were nearest or furthest over.
    worst: [f64; 2],
    least: f64,
    over: f64,
    held: f64,
    stretches: Vec<[f64; 2]>,
}

/// The config's cycle or path run once, its tool's speed judged every millisecond against each region.
pub fn study(entry: &MachineEntry, cfg: &Config) -> Result<Findings, ConfigError> {
    let regions = regions(cfg)?;
    let area = practice::number(cfg, "body_contact.area_m2", 0.0)?;
    let simple = practice::choice(cfg, "body_contact.mass", &MASSES)? == 1;
    let half = |payload: f64| -> Result<f64, ConfigError> {
        let tool = practice::number(cfg, "body_contact.tool_mass_kg", 0.0)?;
        Ok(practice::positive(cfg, "body_contact.moving_mass_kg")? / 2.0 + tool + payload)
    };
    let halves = if simple { [half(0.0)?, half(crate::gripper::payload_mass(cfg)?)?] } else { [0.0; 2] };
    let mut sim = stop::started(entry, cfg)?;
    let axes = sim.machine.axes().to_vec();
    let ways: Vec<usize> =
        (0..axes.len()).filter(|i| axes[*i].unit == "m" && ["x", "y", "z"].contains(&axes[*i].id)).collect();
    if ways.is_empty() {
        return Err(ConfigError::Part("contact-no-tool-point", entry.id.into()));
    }
    let every = (1e-3 / sim.dt).round().max(1.0) as u64;
    let dt = every as f64 * sim.dt;
    let mut watched: Vec<Watched> = regions
        .into_iter()
        .map(|region| Watched {
            region,
            worst: [0.0, f64::INFINITY],
            least: f64::INFINITY,
            over: 0.0,
            held: 0.0,
            stretches: Vec::new(),
        })
        .collect();
    let (mut pose, mut rate) = (vec![0.0; axes.len()], vec![0.0; axes.len()]);
    let (mut run, mut allowed): (Vec<[f64; 2]>, Vec<[f64; 2]>) = Default::default();
    let mut weights = [f64::INFINITY, 0.0f64];
    while stop::passing(&sim)? {
        sim.step();
        if sim.step % every != 0 {
            continue;
        }
        crate::analysis::check_cancelled();
        sim.machine.tool_state(&sim.state, &mut pose, &mut rate);
        let along: Vec<f64> = (0..axes.len()).map(|i| if ways.contains(&i) { rate[i] } else { 0.0 }).collect();
        let speed = along.iter().map(|v| v * v).sum::<f64>().sqrt();
        let time = sim.time();
        // At a crawl there is no direction to weigh the machine in, and nothing to judge.
        if speed < 1e-3 {
            watched.iter_mut().for_each(|w| w.held += dt);
            run.push([time, speed]);
            allowed.push([time, f64::NAN]);
            continue;
        }
        let moving = match simple {
            true => halves[usize::from(sim.control.payload_attached)],
            // A pose the tool has only reached by a spring's give may be none the machine can stand in.
            false => match effective_mass(sim.machine.as_ref(), &pose, &along) {
                Some(mass) => mass,
                None => return Err(ConfigError::Part("contact-no-mass", format!("{time:.3} s"))),
            },
        };
        weights = [weights[0].min(moving), weights[1].max(moving)];
        let mut least = f64::INFINITY;
        for w in &mut watched {
            let may = w.region.permitted_speed(moving, area);
            least = least.min(may);
            w.least = w.least.min(may);
            if speed / may > w.worst[0] / w.worst[1] {
                w.worst = [speed, may];
            }
            w.held += dt * (speed / may).max(1.0);
            if speed > may {
                w.over += dt;
                match w.stretches.last_mut().filter(|s| time - s[1] < 1.5 * dt) {
                    Some(s) => s[1] = time,
                    None => w.stretches.push([time - dt, time]),
                }
            }
        }
        run.push([time, speed]);
        allowed.push([time, least]);
    }
    let whole = stop::passed(&sim);
    let mut found = Findings::new("contact-title");
    found.rows.push(Finding::new("contact_cycle_time", "", sim.time(), "s"));
    if weights[1] > 0.0 {
        found.rows.push(Finding::new("contact_least_mass", "", weights[0], "kg"));
        found.rows.push(Finding::new("contact_largest_mass", "", weights[1], "kg"));
    }
    for w in &watched {
        let name = w.region.name.as_str();
        let mut judged = Finding::new("contact_speed", name, w.worst[0], "m/s").at_most(w.worst[1]);
        if !whole && judged.ok == Some(true) {
            judged.ok = None;
        }
        found.rows.push(judged);
        found.rows.push(Finding::new("contact_least_speed", name, w.least, "m/s"));
        found.rows.push(Finding::new("contact_time_over", name, w.over, "s"));
        found.rows.push(Finding::new("contact_held_time", name, w.held, "s"));
    }
    // The tightest region tells where; the others have their rows.
    if let Some(w) = watched.iter().filter(|w| w.over > 0.0).max_by(|a, b| a.held.total_cmp(&b.held)) {
        let mut told: Vec<String> = w.stretches.iter().take(8).map(|[a, b]| format!("{a:.3} … {b:.3} s")).collect();
        if w.stretches.len() > told.len() {
            told.push("…".into());
        }
        found.note("contact-where", format!("{}: {}", w.region.name, told.join(", ")));
    }
    if !whole {
        found.note("stop-pass-cut", "");
    }
    found.note("contact-estimate", "");
    found.note("contact-head", "");
    found.note("contact-tool-point", "");
    if area == 0.0 {
        found.note("contact-pressure-not-judged", "body_contact.area_m2 = 0");
    } else {
        let open: Vec<&str> =
            watched.iter().filter(|w| w.region.pressure.is_none()).map(|w| w.region.name.as_str()).collect();
        if !open.is_empty() {
            found.note("contact-pressure-not-judged", open.join(", "));
        }
    }
    if cfg.get("body_contact.region").is_err() {
        found.note("contact-source", "");
    }
    practice::assumed(&mut found, cfg, ["body_contact.mass"]);
    found.plots.push(Plot {
        title: "contact-title".into(),
        x_label: "t [s]".into(),
        y_label: "v [m/s]".into(),
        series: vec![("contact-line-speed".into(), run, false), ("contact-line-permitted".into(), allowed, false)],
    });
    Ok(found)
}

/// `body_contact.mass`: the machine's own inertia at the pose, or half its moving mass and the load.
pub const MASSES: [&str; 2] = ["inertia", "half"];

#[cfg(test)]
mod tests {
    use super::*;

    /// A hand of 0.6 kg on 75 N/mm, permitted 2 * 140 = 280 N, against 10 kg: mu = 0.6 * 10 / 10.6 = 0.566038 kg,
    /// sqrt(0.566038 * 75000) = 206.041, v = 280 / 206.041 = 1.35895 m/s. Over 0.5 cm^2 the pressure of 2 * 190 N/cm^2
    /// allows 190 N only: 0.92215 m/s. A chest of 40 kg on 25 N/mm against the same: mu = 8 kg, v = 280 / 447.214 = 0.62610.
    #[test]
    fn the_permitted_speed_is_that_of_two_bodies_and_a_spring() {
        let (hand, chest) = (Region::known("hand").unwrap(), Region::known("chest").unwrap());
        for (v, by_hand) in [
            (hand.permitted_speed(10.0, 0.0), 1.35895),
            (hand.permitted_speed(10.0, 0.5e-4), 0.92215),
            (chest.permitted_speed(10.0, 0.0), 0.62610),
        ] {
            assert!((v - by_hand).abs() < 1e-4, "{v} {by_hand}");
        }
    }

    /// A region of the config's own takes all its numbers from there; one of the table only those it gives; skull and face are
    /// not in it, so that they need their own.
    #[test]
    fn a_config_gives_the_regions_and_their_values() {
        let read = |text: &str| regions(&Config::parse(&format!("format_version = 1\n{text}")).unwrap());
        assert_eq!(read("").unwrap().len(), 10);
        let own = read("[[body_contact.region]]\nname = \"hand\"\nforce_n = 100\n[[body_contact.region]]\nname = \"glove\"\nforce_n = 50\nstiffness_n_m = 1e4\nmass_kg = 1\n").unwrap();
        assert_eq!((own[0].force, own[0].mass, own[1].pressure), (100.0, 0.6, None));
        assert!(read("[[body_contact.region]]\nname = \"face\"\n").is_err());
        assert!(read("[[body_contact.region]]\nname = \"hand\"\nforce = 1\n").is_err());
    }
}
