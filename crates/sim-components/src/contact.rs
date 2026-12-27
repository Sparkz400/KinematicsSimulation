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
//!
//! The other parts hit too, an elbow or a turning tool faster than the tool point. Each part's places r (the ends and
//! the middle of its capsule or box, a box's corners) move with the tool's pose x, dr/dt = J dx/dt, and weigh
//! 1 / (w^T L^-1 w) along the unit vector n of that speed, w = J^T n. Judged by the force alone: how much of a link touches is not known.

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

/// The machine's inertia in tool space at `pose`, row by row, from the energy it has at one unit of speed on each axis and on
/// each two.
fn tool_inertia(machine: &dyn Machine, pose: &[f64]) -> Vec<f64> {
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
    inertia
}

/// 1 / (w^T L^-1 w), kg.
fn weight(inertia: &[f64], w: &[f64]) -> Option<f64> {
    let gives = crate::chain::solve(inertia, w)?;
    Some(1.0 / w.iter().zip(&gives).map(|(a, b)| a * b).sum::<f64>()).filter(|m| m.is_finite() && *m > 0.0)
}

fn norm(v: &[f64]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

/// What the tool point of `machine` at `pose` weighs in the direction of `along` (per axis, zero on the turning ones), kg.
pub fn effective_mass(machine: &dyn Machine, pose: &[f64], along: &[f64]) -> Option<f64> {
    let length = norm(along);
    let u: Vec<f64> = along.iter().map(|v| v / length).collect();
    weight(&tool_inertia(machine, pose), &u)
}

/// The places at which the machine's parts are watched at `pose`, scene coordinates: the ends and the middle of
/// the capsules' middle lines, the middle of each box and, where it can turn, its corners. A free part gives way to a hit
/// at its corner by turning, so that its middle hits heavier.
fn places(machine: &dyn Machine, pose: &[f64]) -> Vec<[f64; 3]> {
    let (mut rest, mut torque) = (Vec::new(), vec![0.0; machine.motors().len()]);
    machine.equilibrium(pose, &mut rest, &mut torque);
    let parts = machine.own_parts(&rest);
    let ends = parts.capsules.iter().flat_map(|c| {
        let middle = std::array::from_fn(|i| 0.5 * (c.from[i] + c.to[i]));
        [c.from, middle, c.to]
    });
    let mut out: Vec<[f64; 3]> = ends.collect();
    for (k, part) in parts.boxes.iter().enumerate() {
        out.push(part.centre);
        let Some((size, turn)) = parts.turns.get(k) else { continue };
        // A cylinder about its own y that spins grazes and does not hit: its middle line's ends.
        let round = parts.round.get(k) == Some(&true);
        for corner in 0..if round { 2 } else { 8 } {
            let sign = |i: usize| if corner >> i & 1 == 1 { 0.5 } else { -0.5 };
            let half = if round { [0.0, sign(0) * size[1], 0.0] } else { std::array::from_fn(|i| sign(i) * size[i]) };
            out.push(std::array::from_fn(|i| part.centre[i] + (0..3).map(|j| turn[i][j] * half[j]).sum::<f64>()));
        }
    }
    out
}

/// A place of the machine's parts as the tool moves: where, how fast (m/s), and what it weighs in that direction (kg).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Moving {
    pub at: [f64; 3],
    pub speed: f64,
    pub mass: f64,
}

/// The places of the machine's parts that move by more than 1 mm/s while the tool is at `pose` with `rate`.
pub fn moving_places(machine: &dyn Machine, pose: &[f64], rate: &[f64]) -> Vec<Moving> {
    moving(machine, pose, rate, &|at| places(machine, at))
}

/// Those of the places `of` a pose that move by more than 1 mm/s.
fn moving(machine: &dyn Machine, pose: &[f64], rate: &[f64], of: &dyn Fn(&[f64]) -> Vec<[f64; 3]>) -> Vec<Moving> {
    /// The step of the difference quotients, m or rad.
    const STEP: f64 = 1e-5;
    let here = of(pose);
    let beside: Vec<[Vec<[f64; 3]>; 2]> = (0..pose.len())
        .map(|i| {
            [STEP, -STEP].map(|by| {
                let mut to = pose.to_vec();
                to[i] += by;
                of(&to)
            })
        })
        .collect();
    if beside.iter().flatten().any(|b| b.len() != here.len()) {
        return Vec::new();
    }
    let inertia = tool_inertia(machine, pose);
    let moves = |(k, at): (usize, &[f64; 3])| {
        let by = |i: usize, axis: usize| (beside[i][0][k][axis] - beside[i][1][k][axis]) / (2.0 * STEP);
        let v: [f64; 3] = std::array::from_fn(|a| (0..pose.len()).map(|i| by(i, a) * rate[i]).sum());
        let speed = norm(&v);
        if !speed.is_finite() || speed < 1e-3 {
            return None;
        }
        let w: Vec<f64> = (0..pose.len()).map(|i| (0..3).map(|a| by(i, a) * v[a] / speed).sum()).collect();
        Some(Moving { at: *at, speed, mass: weight(&inertia, &w)? })
    };
    here.iter().enumerate().filter_map(moves).collect()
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
    /// As `worst`, of the machine's parts, with when and where.
    part: Option<([f64; 2], f64, [f64; 3])>,
}

/// The config's cycle or path run once, the speed of its tool and of its parts judged every millisecond against each region.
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
    // An arm posed by its joints has its tool point in the scene alone.
    let by_joints = ways.is_empty();
    if by_joints && sim.machine.scene_point(sim.control.planned_pos()).is_none() {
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
            part: None,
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
        let point = |at: &[f64]| sim.machine.scene_point(at).into_iter().collect::<Vec<_>>();
        let turned = by_joints.then(|| moving(sim.machine.as_ref(), &pose, &rate, &point).first().copied());
        let speed = turned.map_or_else(|| norm(&along), |tool| tool.map_or(0.0, |t| t.speed));
        let time = sim.time();
        let half = halves[usize::from(sim.control.payload_attached)];
        let mut parts = moving_places(sim.machine.as_ref(), &pose, &rate);
        if simple {
            parts.iter_mut().for_each(|p| p.mass = half);
        }
        // At a crawl there is no direction to weigh the machine in, and nothing to judge at the tool point.
        let moving = match simple {
            _ if speed < 1e-3 => None,
            true => Some(half),
            // A pose the tool has only reached by a spring's give may be none the machine can stand in.
            false => match turned
                .map_or_else(|| effective_mass(sim.machine.as_ref(), &pose, &along), |tool| tool.map(|t| t.mass))
            {
                Some(mass) => Some(mass),
                None => return Err(ConfigError::Part("contact-no-mass", format!("{time:.3} s"))),
            },
        };
        if let Some(moving) = moving {
            weights = [weights[0].min(moving), weights[1].max(moving)];
        }
        let mut least = f64::INFINITY;
        for w in &mut watched {
            let mut use_of = 0.0;
            if let Some(moving) = moving {
                let may = w.region.permitted_speed(moving, area);
                least = least.min(may);
                w.least = w.least.min(may);
                use_of = speed / may;
                if use_of > w.worst[0] / w.worst[1] {
                    w.worst = [speed, may];
                }
            }
            for p in &parts {
                let may = w.region.permitted_speed(p.mass, 0.0);
                use_of = f64::max(use_of, p.speed / may);
                if w.part.is_none_or(|(worst, ..)| p.speed / may > worst[0] / worst[1]) {
                    w.part = Some(([p.speed, may], time, p.at));
                }
            }
            w.held += dt * use_of.max(1.0);
            if use_of > 1.0 {
                w.over += dt;
                match w.stretches.last_mut().filter(|s| time - s[1] < 1.5 * dt) {
                    Some(s) => s[1] = time,
                    None => w.stretches.push([time - dt, time]),
                }
            }
        }
        run.push([time, speed]);
        allowed.push([time, if moving.is_some() { least } else { f64::NAN }]);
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
        for (quantity, worst) in [("contact_speed", Some(w.worst)), ("contact_part_speed", w.part.map(|p| p.0))] {
            let Some([speed, may]) = worst else { continue };
            let mut judged = Finding::new(quantity, name, speed, "m/s").at_most(may);
            if !whole && judged.ok == Some(true) {
                judged.ok = None;
            }
            found.rows.push(judged);
        }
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
    let tightest = watched.iter().filter_map(|w| Some((w, w.part?)));
    if let Some((w, (_, time, at))) = tightest.max_by(|a, b| (a.1.0[0] / a.1.0[1]).total_cmp(&(b.1.0[0] / b.1.0[1]))) {
        let place = at.map(|x| format!("{x:.2}")).join(", ");
        found.note("contact-part-where", format!("{}: {time:.3} s, ({place}) m", w.region.name));
    }
    if !whole {
        found.note("stop-pass-cut", "");
    }
    found.note("contact-estimate", "");
    found.note("contact-head", "");
    found.note(if watched.iter().any(|w| w.part.is_some()) { "contact-parts" } else { "contact-tool-point" }, "");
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
