//! A worn pin between a crank mechanism's last link and what it drives (a slider-crank's rod bearing at the slider, a toggle press's
//! pin at the ram): the slider then has a joint of its own, g, how far it is beyond the place x(q) the links give it, and the pin holds
//! it within its clearance c alone, |g| <= c / 2, by a stiff spring and a damper either side:
//!
//!   m (x' q'' + g'') + m x'' q'^2 + (its weight and the process force along x) = F(g),   F = 0 while |g| < c / 2,
//!
//! and the drive feels F through the links, -F x'. Where the force across the pin turns round the slider flies through the clearance and
//! knocks. The clearance is taken along the slider's guide (the rod leans by a few degrees).
//!
//! The joint is there where the config asks for the fault (`asked_for`), held at 0 until it comes.

use sim_components::inject::{asked_for, law};
use sim_core::{Config, ConfigError};

pub struct Pin {
    /// The clearance at severity 1 and now, m.
    at_full: f64,
    now: f64,
    /// The pin in its bearing once it touches, N/m, and its damper as a share of critical with what it carries.
    stiffness: f64,
    zeta: f64,
    /// The fault has come: the slider is on its own from then on (mended, in a bearing without clearance).
    pub free: bool,
}

impl Pin {
    pub fn from_config(cfg: &Config, kind: &str) -> Result<Option<Self>, ConfigError> {
        if !asked_for(cfg, kind) {
            return Ok(None);
        }
        Ok(Some(Self {
            at_full: law(cfg, "crank_pin_clearance_at_full_m")?,
            now: 0.0,
            stiffness: law(cfg, "crank_pin_stiffness_n_m")?,
            zeta: law(cfg, "crank_pin_damping_ratio")?,
            free: false,
        }))
    }

    pub fn set(&mut self, severity: f64) {
        self.now = severity * self.at_full;
        self.free |= severity > 0.0;
    }

    /// What the pin gives the slider of mass `m` along x at the gap g and its rate, N; the energy in it, J; what its damper takes, W.
    pub fn hold(&self, m: f64, g: f64, rate: f64) -> [f64; 3] {
        let (depth, side) = (g.abs() - 0.5 * self.now, g.signum());
        if depth <= 0.0 {
            return [0.0; 3];
        }
        let (spring, inward) = (self.stiffness * depth, side * rate);
        let push = (spring + 2.0 * self.zeta * (self.stiffness * m).sqrt() * inward).max(0.0);
        [-side * push, 0.5 * spring * depth, (push - spring) * inward]
    }

    /// The parts a step of `dt` is cut into: where the slider knocks its damper takes hold at once. Never 1, which would
    /// allow a base step taken whole (`sim.step_tolerance`): between its knocks the loose slider rings on the pin, and whole
    /// steps left up to 0.7 % of the energy unaccounted for (`the_budget_closes_with_worn_pins_and_cams`).
    pub fn cuts(&self, g: f64, rate: f64, dt: f64) -> u32 {
        let near = g.abs() + 2.0 * rate.abs() * dt > 0.5 * self.now;
        if near && rate.abs() > STILL_M_S { KNOCK_CUTS } else { 2 }
    }
}

/// Below this the slider rests on its pin, m/s.
const STILL_M_S: f64 = 1e-4;
const KNOCK_CUTS: u32 = 8;

/// The gap, its rate and its acceleration from the joints' q, q' and q''; 0 where they hold the crank's angle only.
pub fn gap(q: &[f64], qd: &[f64], qdd: &[f64]) -> [f64; 3] {
    let at = |x: &[f64]| x.get(1).copied().unwrap_or(0.0);
    [at(q), at(qd), at(qdd)]
}

/// What `Mechanism` asks of the worn pin of a mechanism with a field `pin: Option<Pin>`, the methods `worn` and `m_x`, and the slider's
/// owner in the lists.
macro_rules! pin_joint {
    ($part:literal, $kind:literal, $owner:literal) => {
        fn passive_joints(&self) -> Vec<(f64, f64)> {
            self.pin.iter().map(|_| (0.0, 0.0)).collect()
        }
        fn passive_signals(&self) -> Vec<SignalInfo> {
            self.pin.iter().map(|_| SignalInfo::new("pin.play", $owner, "quantity-pin-play", "m")).collect()
        }
        /// (The joint has no damper of its own: the pin's is `loss_row`'s.)
        fn passive_loss_row(&self) -> Option<(&'static str, &'static str)> {
            None
        }
        fn loss_row(&self) -> Option<[&'static str; 3]> {
            self.pin.as_ref().map(|_| ["pin", $owner, "quantity-damping-power"])
        }
        fn loss_power(&self, q: &[f64], qd: &[f64]) -> f64 {
            let [g, gd, _] = crate::pin::gap(q, qd, &[]);
            self.worn().map_or(0.0, |p| p.hold(self.m_x(), g, gd)[2])
        }
        fn substeps_wanted(&self, q: &[f64], qd: &[f64], dt: f64) -> u32 {
            let [g, gd, _] = crate::pin::gap(q, qd, &[]);
            self.worn().map_or(1, |p| p.cuts(g, gd, dt))
        }
        fn fault_parts(&self) -> Vec<sim_core::FaultPart> {
            vec![sim_core::FaultPart { id: $part.into(), kinds: vec![$kind], needs: None }]
        }
        fn set_fault(&mut self, part: &str, kind: &str, severity: f64) -> bool {
            let here = (part, kind) == ($part, $kind);
            self.pin.iter_mut().filter(|_| here).for_each(|p| p.set(severity));
            here
        }
        fn breakage(&self) -> Vec<f64> {
            self.worn().map_or(Vec::new(), |_| vec![1.0])
        }
        fn set_breakage(&mut self, breakage: &[f64]) {
            self.pin.iter_mut().for_each(|p| p.free |= !breakage.is_empty());
        }
    };
}
pub(crate) use pin_joint;

/// The mass matrix and the forces of crank and slider with the slider on its own (`mass[0]` and `bias[0]` those of the fast slider):
/// `m` the slider's mass, `x1` and `x2` x' and x'', `against` its weight and the process force along -x, `process` the latter's share.
/// `held` what the pin gives. `None`: held fast, as built.
pub fn on_its_own(mass: &mut [f64], bias: &mut [f64], [m, x1, x2]: [f64; 3], w: f64, own: Option<[f64; 3]>) {
    let Some([against, process, held]) = own else {
        (mass[1], mass[2], mass[3], bias[1]) = (0.0, 0.0, 1.0, 0.0);
        return;
    };
    (mass[1], mass[2], mass[3]) = (m * x1, m * x1, m);
    bias[0] += process * x1;
    bias[1] = m * x2 * w * w + against - held;
}
