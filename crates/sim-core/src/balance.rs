//! Weight balancing on an axis (`[[balancer]]`, read by `sim_components::balance`): a counterweight, a gas spring or a
//! spring that carries part of what an axis holds up. Each has a travel c(q) that follows the axis, and does its work on
//! c: F(c) shrinks c, so the axis feels -F dc/dq, holds the energy ∫F dc and, with friction, -Ff tanh(c'/v0) dc/dq.
//!
//! - Counterweight: F = m g and c its height, so on a straight axis it goes down by `ratio` m per metre the axis goes up
//!   and helps with m g ratio; the axis moves its mass too, m ratio² more. On a turning joint it sits on a lever,
//!   c = l sin(q - level), with m l².
//! - Gas spring and spring: F = F1 + k c, c how far it is pushed in (a gas spring) or drawn out (a spring). On a turning
//!   joint it stands between a point on the arm and one on the frame, L² = a² + b² - 2 a b cos(q - dead centre).
//!
//! The rope is stiff and does not push: `rope_unloading` is the share of the counterweight's weight that its own
//! acceleration takes off the rope, slack at 1.

use crate::{FrameMomentum, RatingCheck, SignalInfo};

/// Speed over which the friction of a balancer turns round, m/s.
const FRICTION_SPEED: f64 = 0.01;
const G: f64 = 9.80665;

/// How the balancer's travel follows its axis.
#[derive(Debug, Clone, PartialEq)]
pub enum Place {
    /// c = (released - q) ratio, on a straight axis.
    Straight { ratio: f64, released: f64 },
    /// A counterweight on a turning joint's lever, m, level at the joint's position `level`, rad.
    Lever { length: f64, level: f64 },
    /// Between a point `lever` from a turning joint on the arm and one `anchor` from it on the frame, in line at
    /// `dead_centre`: c = `released` - L for one that pushes, L - `released` for one that pulls.
    Strut { lever: f64, anchor: f64, dead_centre: f64, released: f64, pulls: bool },
}

#[derive(Debug, Clone, PartialEq)]
pub struct Balancer {
    /// The axis or joint it works on and those that carry a counterweight along, by id.
    pub axis: String,
    pub carried_by: Vec<String>,
    pub place: Place,
    /// Counterweight, kg; 0 for a spring.
    pub mass: f64,
    /// F at no travel, N, and its rise per metre of travel, N/m (a counterweight's weight and 0).
    pub force: f64,
    pub rate: f64,
    pub friction: f64,
    /// The travel it has, m: 0 to this.
    pub stroke: Option<f64>,
}

#[derive(Debug, Clone, Default)]
pub struct Balance {
    pub items: Vec<Balancer>,
    /// Per item its axis, and the axes that carry it, as the machine counts them (`placed`).
    axis: Vec<usize>,
    carried: Vec<Vec<usize>>,
    /// What a fault has taken: all of them gone, and the share of the springs' force lost.
    lost: bool,
    weak: f64,
}

impl Balancer {
    /// The travel and its rate with the axis's position.
    pub fn travel(&self, q: f64) -> (f64, f64) {
        match self.place {
            Place::Straight { ratio, released } => ((released - q) * ratio, -ratio),
            Place::Lever { length, level } => (length * (q - level).sin(), length * (q - level).cos()),
            Place::Strut { lever: a, anchor: b, dead_centre, released, pulls } => {
                let (sin, cos) = (q - dead_centre).sin_cos();
                let length = (a * a + b * b - 2.0 * a * b * cos).max(0.0).sqrt();
                let rate = if length > 0.0 { a * b * sin / length } else { 0.0 };
                if pulls { (length - released, rate) } else { (released - length, -rate) }
            }
        }
    }
    fn weight(&self) -> bool {
        self.mass > 0.0
    }
    /// Whether the counterweight hangs on a rope.
    fn on_rope(&self) -> bool {
        self.weight() && matches!(self.place, Place::Straight { .. })
    }
}

impl Balance {
    /// `items` on a machine whose axes are `axes` (id, unit); else the index of the first one that does not fit and the key
    /// that is wrong.
    pub fn placed(items: Vec<Balancer>, axes: &[(&str, &str)]) -> Result<Self, String> {
        let find = |id: &str| axes.iter().position(|a| a.0 == id);
        let (mut axis, mut carried) = (Vec::new(), Vec::new());
        for (n, b) in items.iter().enumerate() {
            let turns = !matches!(b.place, Place::Straight { .. });
            let at = find(&b.axis).filter(|&i| (axes[i].1 == "rad") == turns);
            axis.push(at.ok_or_else(|| format!("balancer[{n}].axis"))?);
            let on = b.carried_by.iter().map(|id| find(id).filter(|&i| axes[i].1 == "m" && Some(i) != at)).collect();
            carried.push(Option::<Vec<usize>>::ok_or(on, format!("balancer[{n}].carried_by"))?);
        }
        Ok(Self { items, axis, carried, lost: false, weak: 0.0 })
    }
    pub fn is_empty(&self) -> bool {
        self.items.is_empty()
    }
    fn on(&self, axis: usize) -> impl Iterator<Item = &Balancer> {
        let there = self.items.iter().zip(&self.axis).filter(move |(_, a)| **a == axis);
        there.map(|(b, _)| b).filter(|_| !self.lost)
    }
    /// F(c) with what a fault left of it.
    fn pull(&self, b: &Balancer, c: f64) -> f64 {
        let left = if b.weight() { 1.0 } else { 1.0 - self.weak };
        left * (b.force + b.rate * c)
    }
    /// The force (torque) towards the axis's plus direction at q, friction left out.
    pub fn force(&self, axis: usize, q: f64) -> f64 {
        self.on(axis)
            .map(|b| {
                let (c, dc) = b.travel(q);
                -self.pull(b, c) * dc
            })
            .sum()
    }
    /// Its friction at q and the axis's speed v, against the motion.
    pub fn drag(&self, axis: usize, q: f64, v: f64) -> f64 {
        self.on(axis)
            .map(|b| {
                let dc = b.travel(q).1;
                b.friction * (dc * v / FRICTION_SPEED).tanh() * dc
            })
            .sum()
    }
    /// What the axis moves more of, kg or kg m^2.
    pub fn inertia(&self, axis: usize) -> f64 {
        self.on(axis)
            .map(|b| match b.place {
                Place::Straight { ratio, .. } => b.mass * ratio * ratio,
                Place::Lever { length, .. } => b.mass * length * length,
                Place::Strut { .. } => 0.0,
            })
            .sum()
    }
    /// The energy stored at q, J.
    pub fn potential(&self, axis: usize, q: f64) -> f64 {
        self.on(axis)
            .map(|b| {
                let c = b.travel(q).0;
                0.5 * (self.pull(b, 0.0) + self.pull(b, c)) * c
            })
            .sum()
    }
    /// The counterweights that ride along with `axis`, kg: they do so whether or not their rope still holds.
    pub fn carried(&self, axis: usize) -> f64 {
        self.items.iter().zip(&self.carried).filter(|(_, on)| on.contains(&axis)).map(|(b, _)| b.mass).sum()
    }
    /// The counterweights on `axis` that ride along with `with` as well, kg times their ratio: they go down by that per
    /// metre against what carries them.
    pub fn coupling(&self, axis: usize, with: usize) -> f64 {
        let there = self.items.iter().zip(&self.axis).zip(&self.carried);
        there
            .filter(|((_, a), on)| !self.lost && **a == axis && on.contains(&with))
            .map(|((b, _), _)| if let Place::Straight { ratio, .. } = b.place { b.mass * ratio } else { 0.0 })
            .sum()
    }
    /// The straight axes' counterweights: axis, what carries it, mass and ratio.
    pub fn weights(&self) -> impl Iterator<Item = (usize, &[usize], f64, f64)> {
        let there = self.items.iter().zip(&self.axis).zip(&self.carried).filter(|((b, _), _)| b.on_rope());
        there.map(|((b, a), on)| {
            let Place::Straight { ratio, .. } = b.place else { return (*a, &on[..], 0.0, 0.0) };
            (*a, &on[..], b.mass, if self.lost { 0.0 } else { ratio })
        })
    }
    /// Whether a counterweight sits on a turning joint, whose place in space nothing here knows.
    pub fn has_lever(&self) -> bool {
        self.items.iter().any(|b| matches!(b.place, Place::Lever { .. }))
    }
    /// The straight axes' counterweights in the momentum `f`, hanging along gravity from the origin; `None` where one
    /// rides along or sits on a lever (shortcut: where that is in space only the machine knows).
    pub fn with_weights(&self, mut f: FrameMomentum, q: &[f64], v: &[f64]) -> Option<FrameMomentum> {
        if self.has_lever() || self.carried.iter().any(|on| !on.is_empty()) {
            return None;
        }
        let g = f.gravity.iter().map(|x| x * x).sum::<f64>().sqrt();
        let down = if g > 0.0 { f.gravity.map(|x| x / g) } else { [0.0, 0.0, -1.0] };
        for (i, _, mass, ratio) in self.weights() {
            f.mass += mass;
            let at = down.map(|d| ratio * q[i] * d);
            for k in 0..3 {
                f.linear[k] += mass * ratio * v[i] * down[k];
                f.first_moment[k] += mass * at[k];
                (0..3).for_each(|j| f.inertia[k][j] -= mass * at[k] * at[j]);
                f.inertia[k][k] += mass * (ratio * q[i]).powi(2);
            }
        }
        Some(f)
    }
    pub fn has_friction(&self) -> bool {
        self.items.iter().any(|b| b.friction > 0.0)
    }

    pub fn set_fault(&mut self, part: &str, kind: &str, severity: f64) -> bool {
        match (part, kind, self.is_empty()) {
            ("balancer", "lost", false) => self.lost = severity >= 0.5,
            ("balancer", "weak", false) if self.items.iter().any(|b| !b.weight()) => self.weak = severity,
            _ => return false,
        }
        true
    }
    pub fn fault_parts(&self) -> Option<crate::FaultPart> {
        let kinds = if self.items.iter().any(|b| !b.weight()) { vec!["lost", "weak"] } else { vec!["lost"] };
        (!self.is_empty()).then(|| crate::FaultPart { id: "balancer".into(), kinds, needs: Some("balancer") })
    }

    /// Per balancer its force on the axis, a spring's travel, its place in its stroke and a rope's unloading.
    pub fn signal_infos(&self) -> Vec<SignalInfo> {
        let mut out = Vec::new();
        for (n, b) in self.items.iter().enumerate() {
            let mut add = |id: &str, quantity: &str, unit: &str| {
                out.push(SignalInfo::new(format!("balancer.{}.{id}", n + 1), "group-balancer", quantity, unit));
            };
            let turns = !matches!(b.place, Place::Straight { .. });
            add("force", "quantity-balancer-force", if turns { "N m" } else { "N" });
            if !b.weight() {
                add("travel", "quantity-balancer-travel", "m");
            }
            if b.stroke.is_some() {
                add("stroke_use", "quantity-balancer-stroke-use", "");
            }
            if b.on_rope() {
                add("rope_unloading", "quantity-rope-unloading", "");
            }
        }
        out
    }
    /// `signal_infos`' values at the axes' positions, speeds and accelerations.
    pub fn signals(&self, q: &[f64], v: &[f64], a: &[f64], out: &mut Vec<f64>) {
        for (b, &i) in self.items.iter().zip(&self.axis) {
            let (c, dc) = b.travel(q[i]);
            let drag = b.friction * (dc * v[i] / FRICTION_SPEED).tanh();
            out.push(if self.lost { 0.0 } else { -(self.pull(b, c) + drag) * dc });
            if !b.weight() {
                out.push(c);
            }
            // -1 and 1 at the ends of the stroke.
            out.extend(b.stroke.map(|stroke| 2.0 * c / stroke - 1.0));
            if b.on_rope() {
                out.push(if self.lost { 0.0 } else { (-dc * a[i] / G).max(0.0) });
            }
        }
    }
    pub fn checks(&self) -> Vec<RatingCheck> {
        let mut out = Vec::new();
        for (n, b) in self.items.iter().enumerate() {
            let mut add = |check, signal: &str| {
                let signal = format!("balancer.{}.{signal}", n + 1);
                let (motor, pair) = (None, None);
                out.push(RatingCheck { check, signal, motor, limit: 1.0, life: false, pair, limit_keys: Vec::new() });
            };
            if b.stroke.is_some() {
                add("balancer-stroke", "stroke_use");
            }
            if b.on_rope() {
                add("balancer-rope", "rope_unloading");
            }
        }
        out
    }
}
