//! The attachments' small motions about rest: for the linear model, the mode lists and the plan's inertia. A mesh is on
//! its flank, a belt span straight and a cylinder at its feed pressure, where it settles; a grip is open. The heat, the
//! wear and the books are held.
use super::{BOW, BOW_RATE, BRISTLE, CHANNELS, CURRENT, Drive, HYST, Hold, MODES, Network, PRESSURE, Port, V, X};
use crate::{
    linear::Friction,
    shapes::{abs, as_mode},
};
use sim_core::{Config, ConfigError, Machine, Mode};

/// The attachments as a linear model beside the machine's: per state its rate, and per motor the torque they put on it,
/// each over the states, then the motors' angles, then their speeds.
pub(crate) struct Small {
    pub names: Vec<String>,
    pub rates: Vec<Vec<f64>>,
    pub torque: Vec<Vec<f64>>,
}

/// The attachments' own modes with the rotors held, as `Machine::modes` has the machine's: held, neither moves the other.
/// Lowest first, without friction, at any pose alike; none where the config has no attachments.
pub fn attachment_modes(cfg: &Config, machine: &dyn Machine) -> Result<Vec<Mode>, ConfigError> {
    let Some(small) = Small::new(cfg, machine, &cfg.f64s("start.pose")?, Friction::None)? else { return Ok(vec![]) };
    let n = small.names.len();
    let own: Vec<Vec<[f64; 2]>> = small.rates.iter().map(|r| r[..n].iter().map(|x| [*x, 0.]).collect()).collect();
    let mut out: Vec<Mode> =
        crate::mimo::eigenvalues(&own).into_iter().filter(|l| l[1] > 1e-6 * abs(*l)).map(as_mode).collect();
    out.sort_by(|a, b| a.hz.total_cmp(&b.hz));
    Ok(out)
}

/// `Machine::modes` of `cfg`'s machine at `pose` and its attachments' (`attachment_modes`), lowest first.
pub fn all_modes(cfg: &Config, machine: &dyn Machine, pose: &[f64]) -> Result<Vec<Mode>, ConfigError> {
    let mut out = machine.modes(pose);
    join_modes(&attachment_modes(cfg, machine)?, [&mut out]);
    Ok(out)
}

/// Puts the attachments' modes, the same at every place, among those of each of `places`.
pub fn join_modes<'a>(attached: &[Mode], places: impl IntoIterator<Item = &'a mut Vec<Mode>>) {
    if !attached.is_empty() {
        for modes in places {
            modes.extend(attached);
            modes.sort_by(|a, b| a.hz.total_cmp(&b.hz));
        }
    }
}

impl Port {
    /// As it is for small motions.
    fn at_rest(&mut self, friction: Friction) {
        let e = &mut self.effects;
        if let Some(p) = &mut e.mesh {
            p.backlash_m = 0.;
        }
        if let Some(p) = &mut e.belt {
            p.bow_m = 0.;
        }
        if let Some(p) = e.cylinder.as_mut().filter(|p| p.conductance_m3_s_pa > 0.) {
            p.initial_pa = p.feed_pa;
        }
        if friction == Friction::None {
            // What is left of them in motion is their viscous part (the bristles are held at 0: `moving`).
            if let Some(p) = &mut e.bearing {
                p.rolling = 0.;
            }
        }
    }

    /// The states that move, by their places.
    fn moving(&self, friction: Friction) -> Vec<usize> {
        let (e, stuck) = (&self.effects, friction == Friction::Stuck);
        let mut out = vec![X, V];
        let mut with = |on: bool, states: &[usize]| {
            if on {
                out.extend(states)
            }
        };
        with(stuck && e.friction.is_some(), &[BRISTLE]);
        with(stuck && e.mesh.is_some(), &[HYST]);
        with(e.belt.is_some(), &[BOW, BOW_RATE]);
        with(e.generator.is_some(), &[CURRENT]);
        with(e.cylinder.is_some(), &[PRESSURE]);
        out.extend(MODES..self.size());
        out
    }

    /// The most torque a steady force of it asks its motor (or its brake) to hold, N m: its cylinder's from the pressure at
    /// the start or the feed's, and what pulls at the part in its grip. Its friction, which may help, is not counted on.
    fn steady(&self) -> f64 {
        let e = &self.effects;
        let cylinder = e.cylinder.as_ref().map_or(0., |p| {
            let settled = if p.conductance_m3_s_pa > 0. { p.feed_pa } else { p.initial_pa };
            [p.initial_pa, settled].map(|pa| (pa - p.return_pa).abs()).into_iter().fold(0., f64::max) * p.area_m2
        });
        (cylinder + e.grip.as_ref().map_or(0., |p| p.external_n.abs())) * self.radius_m
    }

    /// What it adds to its motor's inertia where it follows it without giving: its mass, and that of each mode as far as
    /// it takes part, kg m² (kg on a linear motor).
    fn inertia(&self) -> f64 {
        let e = &self.effects;
        let turned = e.alignment.as_ref().map_or(1., |p| p.angle_rad.cos());
        let modes: f64 = e.modes.iter().map(|m| m.mass_kg * m.participation.powi(2)).sum();
        (self.mass_kg + modes) * (self.radius_m * turned).powi(2)
    }
}

/// What the plan and the brakes have to know of the attachments, per motor; zeros without any. The plan and the
/// feedforward take them as mass that follows the shaft. Their friction, drag and steady forces are left to the drives'
/// loops, as a load nobody told the drive of is.
#[derive(Clone, Default, serde::Serialize, serde::Deserialize)]
pub(crate) struct Attached {
    /// kg m² (kg on a linear motor): `Port::inertia`.
    pub inertia: Vec<f64>,
    /// The torque that holds them as they start, N m.
    pub start: Vec<f64>,
    /// The most torque they ask to be held, N m: `Port::steady`.
    pub steady: Vec<f64>,
}

impl Attached {
    pub fn new(cfg: &Config, machine: &dyn Machine) -> Result<Self, ConfigError> {
        let zeros = || vec![0.; machine.motors().len()];
        let mut out = Self { inertia: zeros(), start: zeros(), steady: zeros() };
        let ports = Port::read(cfg, machine)?;
        if ports.is_empty() {
            return Ok(out);
        }
        for p in &ports {
            out.inertia[p.motor] += p.inertia();
            out.steady[p.motor] += p.steady();
        }
        let (mut state, mut held) = (Vec::new(), zeros());
        machine.equilibrium(&cfg.f64s("start.pose")?, &mut state, &mut held);
        let net = Network::new(cfg, machine, &state, &held, 0.)?;
        net.react(&net.memory.origins, &zeros(), 0., &mut out.start);
        out.start.iter_mut().for_each(|t| *t = -*t);
        Ok(out)
    }
}

impl Small {
    /// Of `cfg`'s attachments with the machine at rest at `pose`; `None` without any.
    pub fn new(
        cfg: &Config,
        machine: &dyn Machine,
        pose: &[f64],
        friction: Friction,
    ) -> Result<Option<Self>, ConfigError> {
        if Port::read(cfg, machine)?.is_empty() {
            return Ok(None);
        }
        let motors = machine.motors().len();
        let (mut state, mut held) = (Vec::new(), vec![0.; motors]);
        machine.equilibrium(pose, &mut state, &mut held);
        // (No step is taken: any length does.)
        let mut net = Network::new(cfg, machine, &state, &held, 0.)?;
        let origins = net.memory.origins.clone();
        let mut out = Self { names: vec![], rates: vec![], torque: vec![vec![]; motors] };
        let moving: Vec<Vec<usize>> = net.ports.iter().map(|p| p.moving(friction)).collect();
        let whole = moving.iter().map(Vec::len).sum::<usize>() + 2 * motors;
        out.torque.iter_mut().for_each(|row| row.resize(whole, 0.));
        let mut first = 0;
        for (i, (p, moving)) in net.ports.iter_mut().zip(&moving).enumerate() {
            p.at_rest(friction);
            let mut rest = vec![0.; p.size()];
            p.initial(&mut rest, motors)?;
            let mut rows = vec![vec![0.; whole]; moving.len()];
            // Its states, then every motor's angle and speed (a gyro has another shaft's).
            let states = moving.iter().enumerate().map(|(place, &k)| (first + place, Some(k), 0));
            let shafts = (0..2 * motors).map(|j| (whole - 2 * motors + j, None, j));
            for (column, state, shaft) in states.chain(shafts) {
                let h = 1e-7 * state.map_or(1., |k| rest[k].abs().max(1.));
                let [up, down] = [h, -h].map(|h| {
                    let (mut s, mut angle, mut speed) = (rest.clone(), origins.clone(), vec![0.; motors]);
                    match state {
                        Some(k) => s[k] += h,
                        None if shaft < motors => angle[shaft] += h,
                        None => speed[shaft - motors] += h,
                    }
                    let (mut d, mut torque) = (vec![0.; s.len()], vec![0.; motors]);
                    let origin = origins[p.motor];
                    let drive = Drive { angle: &angle, speed: &speed, origin, time: 0., hold: Hold::default() };
                    p.stage(&s, &mut d, drive, &mut torque);
                    (d, torque)
                });
                for (row, &k) in rows.iter_mut().zip(moving) {
                    row[column] = (up.0[k] - down.0[k]) / (2. * h);
                }
                for (k, row) in out.torque.iter_mut().enumerate() {
                    row[column] += (up.1[k] - down.1[k]) / (2. * h);
                }
            }
            out.names.extend(moving.iter().map(|&k| match CHANNELS.get(k) {
                Some((name, _)) => format!("coupling.{i}.{name}"),
                None => {
                    let what = if (k - MODES).is_multiple_of(2) { "position" } else { "velocity" };
                    format!("coupling.{i}.mode_{}_{what}", (k - MODES) / 2)
                }
            }));
            out.rates.extend(rows);
            first += moving.len();
        }
        Ok(Some(out))
    }
}
