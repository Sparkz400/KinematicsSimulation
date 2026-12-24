//! How an arm's links and a palletiser's rod fail (`Machine::set_fault`), worked out from the arm as built:
//!
//! - `link.<n>` / `bent`: the link has a kink of severity x `fault_law.link_bend_angle_at_full_rad` in its middle, about its
//!   joint's axis (across it where the link stands along that axis). What it carries sits turned and shifted by it; the
//!   controller's own copy of the arm is straight, so the flange is off by that for good.
//! - `link.<n>` / `crack` (effects.link_bending): the link's section keeps 1 + severity (`crack_stiffness_left_at_full` - 1)
//!   of its E I, and holds the nominal bending stress `crack_fracture_stress_at_full_pa` / sqrt(severity) at its root (the
//!   crack's length grows with the severity, K_Ic = s sqrt(pi a)). Beyond it the crack runs through and the link breaks as below.
//! - `link.<n>` / `link_break`, from severity 0.5: the link breaks at `link_break_at` of its length. The stub stays on the arm;
//!   the rest, with all it carries, leaves the dynamics with its energy and falls (`Fallen`). The joints beyond turn what they
//!   turned at zero joints (`idle`), without weight, as in the free fall they are in, and nothing of it reaches the arm. The
//!   flange's pose is then the stub's end.
//! - `link.<n>` / `tube_filled`: water or oil in the hollow link, or a load tied to it: its mass and inertia are 1 + severity x
//!   (`link_filled_mass_at_full` - 1) times those built. `dented` (effects.link_bending): a dent takes the section's height, and it
//!   keeps 1 + severity (`dent_stiffness_left_at_full` - 1) of its E I.
//! - `link.<n>` / `bearing_play`: the joint's bearings let the link tip by severity x `bearing_tilt_at_full_rad` either way across the
//!   joint's axis. The weights beyond press it to one side, about the moment they have there, and it falls over to the other where that
//!   turns round (within `BEARING_LOAD`). The flange moves with it; one-way, as the tip of some 1e-3 rad moves no weight that counts.
//! - `link.<n>` / `yields`: the link holds a moment of `link_yield_moment_at_full_nm` / severity about its joint and bends for good
//!   under more, by what is beyond it over `link_yield_damping_nm_s_rad` (a kink as `bent` has, which stays): a crash bends it.
//! - `bar.<n>` / `bar_break` (effects.bar_rocking), from severity 0.5: the rod that turns the forearm is gone, the forearm
//!   swings on its joint (no stop there), its motor turns the crank alone.
//! - `bar.<n>` / `joint_loose` (effects.bar_rocking): that rod's two pins have severity x `pin_clearance_at_full_m` each, and the forearm
//!   turns by that over the rod's lever either way before the rod holds it (`Rocking::play`).

use super::*;
use sim_components::fallen::Fallen;
use sim_core::FaultPart;

/// The arm as built: what the failures are worked out from.
#[derive(Clone)]
struct Healthy {
    chain: Chain,
    moving: Chain,
    payload: Inertial,
    bending: Vec<BentLink>,
    statics: Vec<Static>,
    bars: Vec<Bar>,
    rocking: Option<Rocking>,
}

/// The arm before the break, bent links and all: what the inverse kinematics and the falling piece are of.
#[derive(Clone)]
struct Whole {
    chain: Chain,
    moving: Chain,
    payload: Inertial,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct LinkState {
    bent: f64,
    crack: f64,
    broken: bool,
    /// The crack has run through.
    through: bool,
    dented: f64,
    filled: f64,
    /// Severities of the bearings' play and of a link too weak for its load, and the kink that has bent into it, rad.
    tipping: f64,
    weak: f64,
    kink: f64,
}

/// The weights' moment across a joint within which its worn bearings let the link fall from one side to the other, N m.
const BEARING_LOAD: f64 = 0.1;

#[derive(Clone)]
pub(super) struct Failures {
    bend_angle: f64,
    crack_left: f64,
    fracture_stress: f64,
    break_at: f64,
    dent_left: f64,
    filled_mass: f64,
    tilt: f64,
    yield_moment: f64,
    yield_damping: f64,
    /// The links a motor of their own bends about their joint.
    driven: Vec<usize>,
    /// The links with a length on a revolute joint; per link E D / 2 / L^2 where it is a tube that bends (else 0).
    links: Vec<usize>,
    fibre: Vec<f64>,
    /// The rod of `Rocking`: its place among `Arm::bars`, and in the config (from 1).
    rod: Option<(usize, usize)>,
    healthy: Healthy,
    /// While a link is bent or broken or the rod is gone.
    whole: Option<Whole>,
    /// Per joint of the mechanism its inertia at zero joints as built, and per mode its mass there.
    idle: Vec<f64>,
    mode_mass: Vec<f64>,
    state: Vec<LinkState>,
    rod_gone: bool,
    rod_loose: f64,
    /// The broken link nearest the base, and per joint of the mechanism the inertia it then turns by itself.
    pub(super) cut: Option<usize>,
    pub(super) phantom: Vec<f64>,
    /// What has come off, by the link it broke at (the count of links for the rod).
    pub(super) fallen: Vec<(usize, Fallen)>,
}

/// The point the link of body `k` of `chain` ends at, in its frame: the next joint, or the flange.
fn end(chain: &Chain, k: usize) -> V3 {
    chain.bodies.get(k + 1).map_or(chain.tip_pos, |next| next.origin_pos)
}

/// The kink's axis in the link's frame: its joint's, or for a link that stands along that one across it.
fn kink_axis(chain: &Chain, k: usize) -> V3 {
    let to = end(chain, k);
    let dir = to.map(|v| v / dot(to, to).sqrt());
    let axis = chain.bodies[k].axis;
    let across = sub(axis, dir.map(|v| v * dot(axis, dir)));
    let size = dot(across, across).sqrt();
    if size < 0.1 {
        let frame = frame_along(dir);
        return [frame[0][0], frame[1][0], frame[2][0]];
    }
    across.map(|v| v / size)
}

/// `payload` with `share` times its mass.
fn shared(payload: Inertial, share: f64) -> Inertial {
    Inertial { mass: share * payload.mass, com: payload.com, inertia: payload.inertia.map(|r| r.map(|v| share * v)) }
}

impl Failures {
    /// Of `arm` as built, before anything of it has failed.
    pub(super) fn of(cfg: &Config, arm: &Arm) -> Result<Self, ConfigError> {
        let law = |name: &str| sim_components::inject::law(cfg, name);
        let u = arm.chain.len();
        let length = |k: usize| dot(end(&arm.chain, k), end(&arm.chain, k)).sqrt();
        let links: Vec<usize> = (0..u).filter(|&k| !arm.chain.bodies[k].prismatic && length(k) >= 1e-3).collect();
        // Worked out without effects.link_bending too, so that the parts are the same with it on and off.
        let fibre = match (cfg.f64s("link_bending.outer_diameter_m"), cfg.f64("link_bending.youngs_modulus_pa")) {
            (Ok(outer), Ok(e)) if outer.len() == u => {
                (0..u).map(|k| if links.contains(&k) { 0.5 * e * outer[k] / length(k).powi(2) } else { 0.0 }).collect()
            }
            _ => vec![0.0; u],
        };
        let rod = match (cfg.f64s("arm.bars_axial_stiffness_n_m"), cfg.f64s("arm.bars_on")) {
            (Ok(k), Ok(on)) => {
                let turns = cfg.f64s("arm.bars_turns_with").unwrap_or_default();
                // (A bar that turns with its own link is merged into it, and not among `Arm::bars`.)
                let own = |i: usize| turns.get(i).is_some_and(|t| *t != on[i]);
                (k.iter().position(|k| *k != 0.0))
                    .filter(|&i| i < on.len() && own(i))
                    .map(|i| ((0..i).filter(|&j| own(j)).count(), i + 1))
            }
            _ => None,
        };
        let across = |k: usize| {
            let (to, axis) = (end(&arm.chain, k), arm.chain.bodies[k].axis);
            let along = cross(axis, to);
            dot(along, along).sqrt() > 0.1 * length(k)
        };
        let driven =
            links.iter().copied().filter(|&k| arm.coupling.is_none() && k < arm.ratios.len() && across(k)).collect();
        let all = arm.ratios.len() + arm.passive_joints().len();
        let (mut mass, mut bias) = (vec![0.0; all * all], vec![0.0; all]);
        arm.dynamics(&vec![0.0; all], &vec![0.0; all], &mut mass, &mut bias);
        // (A four-bar that does not close at zero joints gives none there: 1 kg m^2.)
        let idle = (0..all).map(|i| mass[i * all + i]).map(|j| if j > 0.0 { j } else { 1.0 }).collect();
        Ok(Self {
            bend_angle: law("link_bend_angle_at_full_rad")?,
            crack_left: law("crack_stiffness_left_at_full")?,
            fracture_stress: law("crack_fracture_stress_at_full_pa")?,
            break_at: law("link_break_at")?.min(1.0),
            dent_left: law("dent_stiffness_left_at_full")?,
            filled_mass: law("link_filled_mass_at_full")?,
            tilt: law("bearing_tilt_at_full_rad")?,
            yield_moment: law("link_yield_moment_at_full_nm")?,
            yield_damping: law("link_yield_damping_nm_s_rad")?,
            driven,
            links,
            fibre,
            rod,
            healthy: Healthy {
                chain: arm.chain.clone(),
                moving: arm.moving.clone(),
                payload: arm.payload,
                bending: arm.bending.clone(),
                statics: arm.statics.clone(),
                bars: arm.bars.clone(),
                rocking: arm.rocking.clone(),
            },
            whole: None,
            idle,
            mode_mass: if arm.bending.is_empty() {
                Vec::new()
            } else {
                arm.flex_modes().iter().map(|m| m.mass).collect()
            },
            state: vec![LinkState::default(); u],
            rod_gone: false,
            rod_loose: 0.0,
            cut: None,
            phantom: Vec::new(),
            fallen: Vec::new(),
        })
    }

    fn any(&self) -> bool {
        self.rod_gone || self.rod_loose > 0.0 || self.state.iter().any(|s| *s != LinkState::default())
    }

    /// Whether what came off at link `k` (the count of links: the rod) is off as the failures are now.
    fn off(&self, k: usize) -> bool {
        self.state.get(k).map_or(k == self.state.len() && self.rod_gone, |s| s.broken || s.through)
    }

    /// A link yields under too much load.
    pub(super) fn weak(&self) -> bool {
        self.state.iter().any(|s| s.weak > 0.0)
    }

    /// The share of its E I a cracked or dented link keeps.
    fn left(&self, k: usize) -> f64 {
        let s = &self.state[k];
        (1.0 + s.crack * (self.crack_left - 1.0)) * (1.0 + s.dented * (self.dent_left - 1.0))
    }
}

impl Arm {
    fn failed(&self) -> &Failures {
        self.failures.as_ref().expect("set by build")
    }

    /// The broken link nearest the base.
    pub(super) fn cut(&self) -> Option<usize> {
        self.failures.as_ref().and_then(|f| f.cut)
    }

    /// A mode of a link that has broken, or of one beyond it.
    pub(super) fn dead(&self, l: &BentLink) -> bool {
        self.cut().is_some_and(|b| l.body >= b)
    }

    /// The mass mode `i` of a broken link keeps to itself (`dead`), so that its equation stays solvable.
    pub(super) fn dead_mass(&self, i: usize) -> f64 {
        self.failed().mode_mass[i]
    }

    /// The flange where the arm has it unbroken, its bent links as they are: what the inverse kinematics solves for.
    pub(super) fn whole_tip(&self, q: &[f64]) -> (M3, V3) {
        match self.failures.as_ref().and_then(|f| f.whole.as_ref()) {
            Some(w) => w.chain.tip(&self.full(q)),
            None => self.tip(q),
        }
    }

    /// How far the flange (`whole`: unbroken; else the stub's end) is from where the arm as built has it at joints `q`: x, y,
    /// z and the turn about z. `None` with nothing bent or broken.
    pub(super) fn off_built(&self, q: &[f64], whole: bool) -> Option<[f64; 4]> {
        let f = self.failures.as_ref().filter(|f| f.whole.is_some())?;
        let (rot, at) = if whole { self.whole_tip(q) } else { self.tip(q) };
        let (was_rot, was) = f.healthy.chain.tip(&self.full(q));
        let turned = matmul(&rot, &transpose(&was_rot));
        let by = sub(at, was);
        Some([by[0], by[1], by[2], turned[1][0].atan2(turned[0][0])])
    }

    /// A link's inertial as `set_link_change` makes it.
    pub(super) fn change_link(&mut self, link: usize, inertial: Inertial) {
        self.chain.bodies[link].inertial = inertial;
        self.moving.bodies[link].inertial = inertial;
        let Some(f) = &mut self.failures else { return };
        f.healthy.chain.bodies[link].inertial = inertial;
        f.healthy.moving.bodies[link].inertial = inertial;
        if f.any() {
            self.refault();
        }
    }

    /// The arm as its failures leave it, from the arm as built.
    fn refault(&mut self) {
        let mut f = self.failures.take().expect("set by build");
        let h = &f.healthy;
        (self.chain, self.moving, self.payload) = (h.chain.clone(), h.moving.clone(), h.payload);
        (self.bending, self.statics) = (h.bending.clone(), h.statics.clone());
        (self.bars, self.rocking) = (h.bars.clone(), h.rocking.clone());
        for (k, s) in f.state.iter().enumerate() {
            if s.crack > 0.0 || s.dented > 0.0 {
                let left = f.left(k);
                for link in self.bending.iter_mut().filter(|link| link.body == k) {
                    (link.stiffness, link.bend) = (left * link.stiffness, left * link.bend);
                }
                for st in self.statics.iter_mut().filter(|st| st.poly.body == k) {
                    (st.poly.bend, st.k22) = (left * st.poly.bend, left * st.k22);
                }
            }
            if s.filled > 0.0 {
                let more = 1.0 + s.filled * (f.filled_mass - 1.0);
                for chain in [&mut self.chain, &mut self.moving] {
                    chain.bodies[k].inertial = shared(chain.bodies[k].inertial, more);
                }
            }
            let kink = s.bent * f.bend_angle + s.kink;
            if kink != 0.0 {
                self.bend(k, &about(kink_axis(&h.chain, k), kink), h);
            }
        }
        let whole = || Whole { chain: self.chain.clone(), moving: self.moving.clone(), payload: self.payload };
        f.whole = f.any().then(whole);
        f.cut = f.state.iter().position(|s| s.broken || s.through);
        if let (true, Some((i, _))) = (f.rod_gone, f.rod) {
            self.bars.remove(i);
            if let Some(r) = &mut self.rocking {
                (r.stiffness, r.damping) = (0.0, 0.0);
            }
        }
        if let Some(r) = &mut self.rocking {
            r.play = f.rod_loose * r.play_at_full;
        }
        f.phantom.clear();
        if let Some(b) = f.cut {
            cut_off(&mut self.chain, b, f.break_at);
            cut_off(&mut self.moving, b, f.break_at);
            self.bars.retain(|bar| bar.on <= b && bar.closure.is_none_or(|c| c.crank <= b));
            f.phantom = vec![0.0; f.idle.len()];
            self.failures = Some(f);
            let alone = self.turning_alone(b);
            self.failures.as_mut().expect("just set").phantom = alone;
        } else {
            self.failures = Some(f);
        }
    }

    /// Link `k` with the kink `kink` in its middle: p of what it carries goes to mid + kink (p - mid).
    fn bend(&mut self, k: usize, kink: &M3, built: &Healthy) {
        let to = end(&built.chain, k);
        let mid = to.map(|v| 0.5 * v);
        let moved = |p: V3| add(mid, mul(kink, sub(p, mid)));
        // The outer half's centre, a quarter of the link beyond its middle, carries half of an evenly spread mass.
        let own = sub(mul(kink, to), to).map(|v| v / 8.0);
        // Bodies a parallelogram's bar holds level move with the link's end and do not turn (`held_from`).
        let held = built.bars.iter().filter(|b| b.on < k && k < b.turns).map(|b| b.turns).min() == Some(k + 1);
        let turned = |rot: &M3| if held { *rot } else { matmul(kink, rot) };
        for chain in [&mut self.chain, &mut self.moving] {
            chain.bodies[k].inertial.com = add(chain.bodies[k].inertial.com, own);
            match chain.bodies.get_mut(k + 1) {
                Some(next) => (next.origin_pos, next.origin_rot) = (moved(next.origin_pos), turned(&next.origin_rot)),
                None => (chain.tip_pos, chain.tip_rot) = (moved(chain.tip_pos), turned(&chain.tip_rot)),
            }
        }
        if k + 1 == self.chain.len() {
            let inertia = matmul(&matmul(kink, &self.payload.inertia), &transpose(kink));
            self.payload = Inertial { com: moved(self.payload.com), inertia, ..self.payload };
        }
    }

    /// Per joint of the mechanism, with link `b` broken, the inertia it turns by itself: as at zero joints where it moves
    /// nothing up to the break, a thousandth of that where the stub has next to none about it (a turn about its own line).
    fn turning_alone(&self, b: usize) -> Vec<f64> {
        let (idle, n) = (&self.failed().idle, self.ratios.len());
        let holds = |i: usize| match (&self.coupling, &self.rocking) {
            (Some(rows), _) if i < n => rows[..=b].iter().any(|r| r[i] != 0.0),
            (None, _) if i < n => i <= b,
            (_, Some(rock)) if i == n => rock.first <= b,
            _ => false,
        };
        let all = idle.len();
        let mut mass = vec![0.0; all * all];
        self.dynamics(&vec![0.0; all], &vec![0.0; all], &mut mass, &mut vec![0.0; all]);
        (0..all)
            .map(|i| match holds(i) {
                false => idle[i],
                true if mass[i * all + i] < 1e-3 * idle[i] => 1e-3 * idle[i],
                true => 0.0,
            })
            .collect()
    }

    pub(super) fn failure_parts(&self) -> Vec<FaultPart> {
        let f = self.failed();
        let part = |k: &usize, kinds, needs| FaultPart { id: format!("link.{}", k + 1), kinds, needs };
        let mut parts: Vec<FaultPart> =
            f.links.iter().map(|k| part(k, vec!["bent", "link_break", "tube_filled", "bearing_play"], None)).collect();
        parts.extend(f.driven.iter().map(|k| part(k, vec!["yields"], Some("joint_elasticity"))));
        let tubes = f.links.iter().filter(|k| f.fibre[**k] > 0.0);
        parts.extend(tubes.map(|k| part(k, vec!["crack", "dented"], Some("link_bending"))));
        parts.extend(f.rod.map(|(_, n)| FaultPart {
            id: format!("bar.{n}"),
            kinds: vec!["bar_break", "joint_loose"],
            needs: Some("bar_rocking"),
        }));
        parts
    }

    pub(super) fn fail(&mut self, part: &str, kind: &str, severity: f64) -> bool {
        let Some(f) = &mut self.failures else { return false };
        if f.rod.is_some_and(|(_, n)| part == format!("bar.{n}")) {
            match kind {
                "bar_break" => f.rod_gone = severity >= 0.5 && f.healthy.rocking.is_some(),
                "joint_loose" => f.rod_loose = severity,
                _ => return false,
            }
        } else {
            let link = part.strip_prefix("link.").and_then(|n| n.parse::<usize>().ok()?.checked_sub(1));
            let Some(k) = link.filter(|k| f.links.contains(k)) else { return false };
            let state = &mut f.state[k];
            match kind {
                "bent" => state.bent = severity,
                "dented" => state.dented = severity,
                "tube_filled" => state.filled = severity,
                "bearing_play" => state.tipping = severity,
                "yields" => {
                    state.weak = severity;
                    if severity == 0.0 {
                        state.kink = 0.0;
                    }
                }
                "link_break" => state.broken = severity >= 0.5,
                "crack" => {
                    state.crack = severity;
                    state.through &= severity > 0.0;
                }
                _ => return false,
            }
        }
        let mut fallen = std::mem::take(&mut f.fallen);
        fallen.retain(|(k, _)| f.off(*k));
        f.fallen = fallen;
        self.refault();
        true
    }

    /// Links lie tipped in worn bearings.
    pub(super) fn tips(&self) -> bool {
        self.failures.as_ref().is_some_and(|f| f.state.iter().any(|s| s.tipping > 0.0))
    }

    /// The flange `(rot, at)` at the mechanism's joints `q` with the links tipped in their bearings, each about the moment that the
    /// weights beyond it have across its joint.
    pub(super) fn tipped(&self, q: &[f64], (mut rot, mut at): (M3, V3)) -> (M3, V3) {
        let Some(f) = self.failures.as_ref().filter(|_| self.tips()) else { return (rot, at) };
        let states = self.states(q, &vec![0.0; q.len()]);
        let reach = f.cut.map_or(f.state.len(), |b| b + 1);
        for (k, s) in f.state[..reach].iter().enumerate().filter(|(_, s)| s.tipping > 0.0) {
            let (joint, axis) = (states[k].origin, states[k].axis);
            let moment = states[k..]
                .iter()
                .fold([0.0; 3], |m, b| add(m, cross(sub(b.com, joint), [0.0, 0.0, -b.inertial.mass * self.g])));
            let over = sub(moment, axis.map(|a| a * dot(axis, moment)));
            let size = dot(over, over).sqrt();
            if size > 0.0 {
                let by = s.tipping * f.tilt * (size / BEARING_LOAD).tanh();
                let turn = about(over.map(|v| v / size), by);
                (rot, at) = (matmul(&turn, &rot), add(joint, mul(&turn, sub(at, joint))));
            }
        }
        (rot, at)
    }

    /// The links whose joints pass on more than they hold bend on for `dt`, `load` the drives' torque at each joint.
    pub(super) fn give(&mut self, load: &[f64], dt: f64) -> bool {
        let Some(f) = self.failures.as_mut().filter(|f| f.weak()) else { return false };
        let mut bent = false;
        for (k, s) in f.state.iter_mut().enumerate().filter(|(_, s)| s.weak > 0.0 && !s.broken && !s.through) {
            let over = load[k].abs() - f.yield_moment / s.weak;
            if over > 0.0 {
                // The outer half stays behind what the drive turns it with.
                s.kink -= load[k].signum() * over / f.yield_damping * dt;
                bent = true;
            }
        }
        if bent {
            self.refault();
        }
        bent
    }

    /// What has just come off at link `k` (the count of links: the rod), from the joints `q` and speeds `qd`: its outline, its
    /// centre and that centre's speed (its momentum over its mass), its spin the broken link's.
    fn piece(&self, k: usize, q: &[f64], qd: &[f64]) -> Option<Fallen> {
        // The base's frame stands on the floor.
        let size = [0.5 * self.link_width(k + 1), 0.0];
        let f = self.failed();
        let w = f.whole.as_ref()?;
        let joints = |v: &[f64]| {
            let mut v = self.moving_joints(v);
            v.resize(w.moving.len(), 0.0);
            v
        };
        let carried = self.swing.is_none() && self.payload_share > 0.0 && w.payload.mass > 0.0;
        let extra = carried.then(|| shared(w.payload, self.payload_share));
        let states = w.moving.body_states(&joints(q), &joints(qd), extra);
        if k == f.state.len() {
            let bar = Self::bar_state(&f.healthy.bars[f.rod?.0], &states);
            let far = add(bar.com, sub(bar.com, bar.origin));
            return Some(Fallen::new(&[[bar.origin, far]], bar.com, bar.velocity, bar.spin, size));
        }
        let (b, to, full) = (&states[k], end(&w.chain, k), self.full(q));
        let along = |share: f64| add(b.origin, mul(&b.rot, to.map(|v| share * v)));
        let mut points = vec![along(f.break_at)];
        points.extend(w.chain.frames(&full)[k + 1..].iter().map(|frame| frame.1));
        points.push(w.chain.tip(&full).1);
        let outline: Vec<[V3; 2]> = points.windows(2).map(|p| [p[0], p[1]]).filter(|p| p[0] != p[1]).collect();
        // The link's outer part, its centre halfway along it, then all bodies beyond (a payload let go of the swing not).
        let outer = along(0.5 * (1.0 + f.break_at));
        let own = add(b.velocity, cross(b.spin, sub(outer, b.com)));
        let bodies = if self.attached { states.len() } else { w.chain.len() };
        let beyond = states[..bodies].iter().skip(k + 1).map(|s| (s.inertial.mass, s.com, s.velocity));
        let (mut mass, mut com, mut momentum) = (0.0, [0.0; 3], [0.0; 3]);
        for (m, at, v) in std::iter::once(((1.0 - f.break_at) * b.inertial.mass, outer, own)).chain(beyond) {
            mass += m;
            com = add(com, at.map(|x| m * x));
            momentum = add(momentum, v.map(|x| m * x));
        }
        if !(mass > 0.0) {
            return Some(Fallen::new(&outline, outer, own, b.spin, size));
        }
        Some(Fallen::new(&outline, com.map(|v| v / mass), momentum.map(|v| v / mass), b.spin, size))
    }

    /// What has come off by the failures as they are now and is not falling yet.
    pub(super) fn drop_pieces(&mut self, q: &[f64], qd: &[f64]) {
        let f = self.failed();
        for k in f.cut.into_iter().chain(f.rod_gone.then_some(f.state.len())).collect::<Vec<_>>() {
            if !self.failed().fallen.iter().any(|(at, _)| *at == k)
                && let Some(piece) = self.piece(k, q, qd)
            {
                self.failures.as_mut().expect("set by build").fallen.push((k, piece));
            }
        }
    }

    /// The nominal bending stress at the root of link `k`, Pa, at the modes' deflections `d`: M D / (2 I), the two planes square
    /// to each other, E I what the crack leaves. One-way M = E I w''(0) d / L^2 summed over a plane's two shapes, exact under a
    /// tip force and a tip moment. Two-way the tip force F and moment N that load the exact mode and the static shape as they
    /// are, Q_1 = F + w_1'(1) N / L and Q_p = F + 3/2 N / L, give M = F L + N: exact under those too, the link's own weight and
    /// the mode's swinging within 12 %.
    fn root_stress(&self, k: usize, q: &[f64], d: &[f64]) -> f64 {
        let mut planes = [0.0; 2];
        for (l, d) in self.bending.iter().zip(d).filter(|(l, _)| l.body == k && l.kind != FlexKind::Twist) {
            planes[usize::from(l.in_plane)] += l.shape.map_or(0.0, |[a, _]| 2.0 * a) * d;
        }
        if self.statics.iter().any(|st| st.poly.body == k) {
            let states = self.bodies(q, &vec![0.0; q.len()]);
            for (st, (load, _)) in
                self.statics.iter().zip(self.static_loads(&states)).filter(|(st, _)| st.poly.body == k)
            {
                // In E I / L^3.
                let on_mode = self.bending[st.mode].stiffness / st.poly.bend * d[st.mode];
                let on_static = load / st.poly.bend + st.c * on_mode;
                let moment = (on_static - on_mode) / (1.5 - CANTILEVER_TIP_SLOPE);
                planes[usize::from(st.poly.in_plane)] += on_mode - (CANTILEVER_TIP_SLOPE - 1.0) * moment;
            }
        }
        self.failed().left(k) * self.failed().fibre[k] * planes[0].hypot(planes[1])
    }

    /// The cracked link whose stress is beyond what its crack holds, if any.
    pub(super) fn giving_way(&self, q: &[f64], d: &[f64]) -> Option<usize> {
        let f = self.failures.as_ref()?;
        (0..f.cut.unwrap_or(f.state.len())).find(|&k| {
            let crack = f.state[k].crack;
            crack > 0.0 && self.root_stress(k, q, d) > f.fracture_stress / crack.sqrt()
        })
    }

    pub(super) fn run_through(&mut self, k: usize, q: &[f64], qd: &[f64]) {
        self.failures.as_mut().expect("set by build").state[k].through = true;
        self.refault();
        self.drop_pieces(q, qd);
    }

    /// 1 per link whose crack has run through (0 else), the kink that has bent into each, then per piece that came off its link and
    /// itself.
    pub(super) fn failures_kept(&self) -> Vec<f64> {
        let f = self.failed();
        if f.fallen.is_empty() && f.state.iter().all(|s| s.kink == 0.0) {
            return Vec::new();
        }
        let mut out: Vec<f64> = f.state.iter().map(|s| f64::from(u8::from(s.through))).collect();
        out.extend(f.state.iter().map(|s| s.kink));
        for (k, piece) in &f.fallen {
            out.push(*k as f64);
            piece.write(&mut out);
        }
        out
    }

    pub(super) fn keep_failures(&mut self, kept: &[f64]) {
        let Some(f) = &mut self.failures else { return };
        if kept.is_empty() && f.fallen.is_empty() && f.state.iter().all(|s| s.kink == 0.0) {
            return;
        }
        let links = f.state.len();
        let (through, rest) = kept.split_at(kept.len().min(links));
        let (kinks, mut rest) = rest.split_at(rest.len().min(links));
        for (k, s) in f.state.iter_mut().enumerate() {
            s.through = s.crack > 0.0 && through.get(k) == Some(&1.0);
            s.kink = kinks.get(k).copied().filter(|_| s.weak > 0.0).unwrap_or(0.0);
        }
        f.fallen.clear();
        while let Some((k, after)) = rest.split_first() {
            rest = after;
            let Some(piece) = Fallen::read(&mut rest) else { break };
            if f.off(*k as usize) {
                f.fallen.push((*k as usize, piece));
            }
        }
        self.refault();
    }
}

/// `chain` broken at `at` of link `b`: the stub keeps its share, everything beyond has no mass and sits on the stub's end.
fn cut_off(chain: &mut Chain, b: usize, at: f64) {
    let to = end(chain, b);
    let dir = to.map(|v| v / dot(to, to).sqrt());
    let own = chain.bodies[b].inertial;
    // A slender link: its mass and centre by the length, its inertia across it by the cube, about its line as the mass.
    let line = dot(dir, mul(&own.inertia, dir)) * (at - at.powi(3));
    chain.bodies[b].inertial = Inertial {
        mass: at * own.mass,
        com: own.com.map(|v| at * v),
        inertia: std::array::from_fn(|r| {
            std::array::from_fn(|c| at.powi(3) * own.inertia[r][c] + line * dir[r] * dir[c])
        }),
    };
    chain.tip_pos = if b + 1 == chain.len() { chain.tip_pos.map(|v| at * v) } else { [0.0; 3] };
    for (k, body) in chain.bodies.iter_mut().enumerate().skip(b + 1) {
        body.inertial = Inertial::default();
        body.origin_pos = if k == b + 1 { body.origin_pos.map(|v| at * v) } else { [0.0; 3] };
        if body.prismatic {
            body.axis = [0.0; 3];
        }
    }
}
