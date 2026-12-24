//! What can be wrong with one cable (`Machine::set_fault`, part `cable.<winch id>`), all of it with the elastic cables only:
//!
//! - `snap`, from severity 0.5: gone from the platform's forces, the drum's and the energy.
//! - `anchor_shift`: its pulley on the frame has given way towards the frame's middle, square to the cable's run from the winch
//!   (`Cable::ref_x`), by severity x `fault_law.cable_anchor_shift_at_full_m`.
//! - `spooling`: it lies on its own turns, the drum's radius larger by severity x `drum_radius_added_at_full`, so that it pays out and
//!   takes in that much more than the drive counts, right at the start pose alone.
//! - `slack`: the winch has paid out severity x `cable_paid_out_at_full_m` too much.
//! - `stretched`: it has crept, longer by the share severity x `cable_creep_at_full`, and keeps 1 + severity x
//!   (`cable_stretched_stiffness_left_at_full` - 1) of its E A.
//! - `frayed`: strands are gone: it keeps 1 + severity x (`strand_stiffness_left_at_full` - 1) of its E A, and by
//!   `cable_strength_left_at_full` in the same way of its breaking load (`cable.breaking_load_n`). Pulled harder than that it snaps, for
//!   good.
//! - `pulley_detached`, from severity 0.5: the pulley is off its mount, and the cable runs straight from its drum
//!   (`frame.run_lengths_m` away along the winch's direction), over nothing. What it ran round the corner hangs loose.
//! - `caught`: the cable has caught half-way along its free run, where it is as the fault comes, on something that stands still. What
//!   is between there and the platform pulls from there (its E A over its own length), what is before it no longer follows the
//!   platform. The place holds up to severity x `cable_snag_grip_at_full_n` of difference between the two; beyond that the cable drags
//!   through it. (Its weight hangs on the two parts; its moving mass, `effects.cable_inertia`, is counted at the drum.)

use super::*;
use sim_components::inject::law;

const KINDS: [&str; 8] =
    ["snap", "anchor_shift", "spooling", "slack", "stretched", "frayed", "pulley_detached", "caught"];

/// The laws at severity 1 (above), and the breaking load.
#[derive(Debug, Clone)]
pub(super) struct Laws {
    paid_out: f64,
    creep: f64,
    stretched_left: f64,
    frayed_left: f64,
    strength_left: f64,
    grip: f64,
    breaking: f64,
}

impl Laws {
    pub(super) fn from_config(cfg: &Config) -> Result<Self, ConfigError> {
        Ok(Self {
            paid_out: law(cfg, "cable_paid_out_at_full_m")?,
            creep: law(cfg, "cable_creep_at_full")?,
            stretched_left: law(cfg, "cable_stretched_stiffness_left_at_full")?,
            frayed_left: law(cfg, "strand_stiffness_left_at_full")?,
            strength_left: law(cfg, "cable_strength_left_at_full")?,
            grip: law(cfg, "cable_snag_grip_at_full_n")?,
            breaking: cfg.positive("cable.breaking_load_n")?,
        })
    }
}

#[derive(Debug, Clone, Default)]
pub(super) struct Wrong {
    /// Free cable there is besides what the drum has paid out: m, and a share of that.
    pub(super) longer: f64,
    pub(super) creep: f64,
    paid_out: f64,
    /// Severities.
    snapped: bool,
    shift: f64,
    stretched: f64,
    frayed: f64,
    detached: bool,
    /// It has snapped under its load.
    parted: bool,
    /// What the place it has caught at holds, N, and that place once it has.
    grip: f64,
    pub(super) caught: Option<Caught>,
}

/// Where a cable has caught, how high that is over its pulley, the way from the pulley there, and its free length beyond.
#[derive(Debug, Clone, Copy)]
pub(super) struct Caught {
    at: V3,
    pub(super) rise: f64,
    before: f64,
    pub(super) beyond: f64,
    /// How fast it dragged through to the platform's side in the last step, m/s: that much of the ends' speeds strains nothing.
    drags: f64,
}

/// What a part of a caught cable pulls with, N, by its spring alone and with its damper; its spring's share on the drum; its loss, W.
pub(super) struct Pull {
    pub(super) spring: f64,
    pub(super) total: f64,
    pub(super) on_drum: f64,
    pub(super) loss: f64,
}

/// A piece `length` long of free length `free`, longer by `rate` m/s with `more` m/s of cable coming in where it is caught. (What its
/// damper gives at that end is lost there: the loss is that on the whole of `rate`.)
fn pull(ea: f64, damping: f64, length: f64, free: f64, rate: f64, more: f64) -> Pull {
    let e = length - free;
    let spring = (ea * e / free).max(0.0);
    let total = if e > 0.0 { (spring + damping / free * (rate - more)).max(0.0) } else { 0.0 };
    let damper = total - spring;
    Pull { spring, total, on_drum: spring * (1.0 + e / (2.0 * free)) + damper, loss: damper * rate }
}

impl Caught {
    /// Between the place and the platform, and between the drum and the place.
    pub(super) fn pulls(&self, s: &Span, damping: f64, rate: f64, free: f64, free_rate: f64) -> [Pull; 2] {
        [
            pull(s.ea, damping, s.length, self.beyond, rate, self.drags),
            pull(s.ea, damping, self.before, free - self.beyond, -free_rate, -self.drags),
        ]
    }

    fn energy(&self, s: &Span, free: f64) -> f64 {
        let of = |length: f64, free: f64| 0.5 * s.ea * (length - free).max(0.0).powi(2) / free;
        of(s.length, self.beyond) + of(self.before, free - self.beyond)
    }
}

impl CableRobot {
    /// The free length of cable `k`'s run to the platform, of all that is off its drum.
    pub(super) fn free_span(&self, k: usize, free: f64) -> f64 {
        self.wrong[k].caught.map_or(free, |c| c.beyond)
    }

    /// The energy in cable `k`'s spring, or in the two it has where it has caught.
    pub(super) fn cable_energy(&self, k: usize, s: &Span, free: f64) -> f64 {
        self.wrong[k].caught.map_or_else(|| self.spring_energy(s, free), |c| c.energy(s, free))
    }

    pub(super) fn cable_parts(&self) -> Vec<sim_core::FaultPart> {
        (0..self.m())
            .map(|k| sim_core::FaultPart {
                id: format!("cable.{}", MOTOR_IDS[k]),
                kinds: KINDS.to_vec(),
                needs: Some("cable_stretch"),
            })
            .collect()
    }

    fn cable_of(&self, part: &str) -> Option<usize> {
        part.strip_prefix("cable.").and_then(|id| MOTOR_IDS[..self.m()].iter().position(|m| *m == id))
    }

    pub(super) fn set_cable_fault(&mut self, part: &str, kind: &str, severity: f64) -> bool {
        let Some(k) = self.cable_of(part) else { return false };
        let w = &mut self.wrong[k];
        match kind {
            "snap" => w.snapped = severity >= 0.5,
            "anchor_shift" => w.shift = severity * self.shift_at_full,
            "spooling" => self.spooling[k] = severity * self.spooling_at_full,
            "slack" => w.paid_out = severity * self.laws.paid_out,
            "stretched" => w.stretched = severity,
            "frayed" => w.frayed = severity,
            "pulley_detached" => w.detached = severity >= 0.5,
            "caught" => w.grip = severity * self.laws.grip,
            _ => return false,
        }
        if w.grip == 0.0 {
            w.caught = None;
        }
        w.parted &= w.frayed > 0.0;
        w.creep = w.stretched * self.laws.creep;
        self.remount(k);
        true
    }

    /// Cable `k` as its faults leave it.
    fn remount(&mut self, k: usize) {
        let (w, c) = (&mut self.wrong[k], &mut self.cables[k]);
        let left = |severity: f64, at_full: f64| 1.0 + severity * (at_full - 1.0);
        c.ea = self.ea * left(w.stretched, self.laws.stretched_left) * left(w.frayed, self.laws.frayed_left);
        c.exit = add(self.frame[k], scale(c.ref_x, w.shift));
        c.radius = self.pulley;
        w.longer = w.paid_out;
        if w.detached {
            c.exit = add(c.exit, scale(c.axis, self.drums[k]));
            c.radius = 0.0;
            w.longer += self.drums[k];
        }
        if let Some(caught) = w.caught {
            c.exit = caught.at;
            c.radius = 0.0;
        }
        self.cut[k] = w.snapped || w.parted;
        self.last = Last::default();
    }

    /// A cable that is to catch does so where it is.
    pub(super) fn catch_cable(&mut self, s: &[f64], part: &str) {
        let Some(k) = self.cable_of(part).filter(|&k| self.wrong[k].grip > 0.0 && self.wrong[k].caught.is_none())
        else {
            return;
        };
        let Some(spans) = self.spans(self.platform(s).0) else { return };
        let (drums, rates, ..) = self.winch_state(s, &spans);
        let (free, span) = (self.paid(&drums, &rates).0[k], spans[k]);
        let half = 0.5 * span.straight;
        let at = sub(span.exit, scale(span.u, half));
        // (At the same strain on both sides.)
        self.wrong[k].caught = Some(Caught {
            at,
            rise: at[2] - self.cables[k].exit[2],
            before: span.length - half,
            beyond: free * half / span.length,
            drags: 0.0,
        });
        self.remount(k);
    }

    /// After a step: frayed cables pulled too hard are gone, and caught ones have dragged through.
    pub(super) fn cables_give(&mut self, s: &[f64], dt: f64) {
        if !self.wrong.iter().any(|w| (w.frayed > 0.0 && !w.parted) || w.caught.is_some()) {
            return;
        }
        let Some(spans) = self.spans(self.platform(s).0) else { return };
        let (before, (drums, rates, ..)) = (self.energy(s), self.winch_state(s, &spans));
        let free = self.paid(&drums, &rates).0;
        let mut given = false;
        for k in 0..self.m() {
            let span = spans[k];
            let pulls = |c: &Caught| c.pulls(&span, 0.0, 0.0, free[k], 0.0).map(|p| p.spring);
            if let Some(mut caught) = self.wrong[k].caught {
                let grip = self.wrong[k].grip;
                let more = |c: &Caught| {
                    let [far, near] = pulls(c);
                    far - near
                };
                let was = caught.beyond;
                if more(&caught).abs() > grip {
                    // The difference falls as cable comes through to the platform's side.
                    let held = grip.copysign(more(&caught));
                    let (mut low, mut high) = (0.0, free[k]);
                    for _ in 0..60 {
                        caught.beyond = 0.5 * (low + high);
                        *(if more(&caught) > held { &mut low } else { &mut high }) = caught.beyond;
                    }
                    given = true;
                }
                caught.drags = (caught.beyond - was) / dt;
                self.wrong[k].caught = Some(caught);
            }
            let left = 1.0 + self.wrong[k].frayed * (self.laws.strength_left - 1.0);
            let tension = match &self.wrong[k].caught {
                Some(c) => pulls(c).into_iter().fold(0.0, f64::max),
                None => sagged(span.ea * (span.length - free[k]) / free[k], span.sag),
            };
            if self.wrong[k].frayed > 0.0 && !self.cut[k] && tension > left * self.laws.breaking {
                self.wrong[k].parted = true;
                self.remount(k);
                given = true;
            }
        }
        if given {
            self.fault_energy += self.energy(s) - before;
        }
    }

    /// Per cable: parted, caught, and where (`Caught`). Empty with none of either.
    pub(super) fn cable_breakage(&self) -> Vec<f64> {
        if !self.wrong.iter().any(|w| w.parted || w.caught.is_some()) {
            return Vec::new();
        }
        let one = |w: &Wrong| {
            let c = w.caught.unwrap_or(Caught { at: [0.0; 3], rise: 0.0, before: 0.0, beyond: 0.0, drags: 0.0 });
            let flag = |b: bool| f64::from(u8::from(b));
            [flag(w.parted), flag(w.caught.is_some()), c.at[0], c.at[1], c.at[2], c.rise, c.before, c.beyond, c.drags]
        };
        self.wrong.iter().flat_map(one).collect()
    }

    pub(super) fn set_cable_breakage(&mut self, kept: &[f64]) {
        for k in 0..self.m() {
            let was = kept.as_chunks::<9>().0.get(k).copied().unwrap_or_default();
            let w = &mut self.wrong[k];
            let caught = (w.caught.is_some(), w.parted);
            w.parted = w.frayed > 0.0 && was[0] == 1.0;
            w.caught = (w.grip > 0.0 && was[1] == 1.0).then_some(Caught {
                at: [was[2], was[3], was[4]],
                rise: was[5],
                before: was[6],
                beyond: was[7],
                drags: was[8],
            });
            if caught != (false, false) || w.parted || w.caught.is_some() {
                self.remount(k);
            }
        }
    }
}
