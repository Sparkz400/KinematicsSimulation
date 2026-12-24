//! Picking from a moving belt conveyor: parts ride on a belt through a pick window; the tool meets each part with the
//! belt's speed, moves with it while the gripper closes, lifts off and places it at a fixed place or onto a second
//! moving belt. Works on any machine whose tool axes are Cartesian positions (a delta, a gantry), through the tool
//! pose alone; all vectors are tool poses or tool velocities, one value per axis (0 on a rotation axis).
//!
//! Every move of a pass is a superposition: a jerk-limited straight move (`profile::Move`) from where the phase starts
//! to a point Q, plus a belt term whose velocity blends from the start velocity `va` to the end velocity `vb` as
//! `va + (vb - va) h(u)`, `h(u) = 3u^2 - 2u^3`, u = t / T: zero acceleration at both ends, so the phases join without a
//! jump in acceleration. The belt term covers `T (va + vb) / 2`; a target that moves with `vb` is met at T when
//! `Q = target(0) + T (vb - va) / 2`. The move is planned with each axis's limits less what the belt term takes
//! (`max(|va|, |vb|)` of the speed, `1.5 |vb - va| / T` of the acceleration, `6 |vb - va| / T^2` of the jerk), and
//! T is the shortest time in which the move to that Q fits (`intercept`).
//!
//! While the belt is still on its ramp the part speeds up: the intercept then meets it where it is at T with its speed
//! at T (`intercept_moving`), and the grip follows the belt's own motion (`Track`). The acceleration of the setpoint
//! steps by the belt's (speed / ramp) where the grip begins and ends.
//!
//! With input shaping the setpoint is the plan's weighted copies (`Controller::shape`): a plan at the belt's speed
//! arrives the mean of the shaper's delays behind, and on the part only once the whole shaper has passed. So a pass
//! plans for the part that far ahead on each axis, and its grip and release are longer by the shaper's span; the grip
//! as `Pass::holds` and `Conveyor::gripping` count it begins once the shaped setpoint is on the part.

use crate::board::{Board, Seat, Turn};
use crate::parts::PartSource;
use crate::profile::Move;
use sim_core::{AxisInfo, Config, ConfigError};

type Result<T> = std::result::Result<T, ConfigError>;

/// The conveyor of `[conveyor]` and how far it has got: the parts picked and missed so far.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct Conveyor {
    /// Unit vector along the belt in tool coordinates, and the belt's speed, m/s, which it reaches `ramp` seconds after
    /// the start at a constant acceleration.
    pub direction: Vec<f64>,
    pub speed: f64,
    pub ramp: f64,
    /// The tool pose that grips a part where it enters the belt (belt position 0), and the belt's length from there.
    pub origin: Vec<f64>,
    pub length: f64,
    /// Parts pass the origin at `n pitch + arrivals[j]`, n = 0, 1, ...
    pub pitch: f64,
    pub arrivals: Vec<f64>,
    /// The stretch of the belt, from the origin, in which the gripper may close: from its start to its end.
    pub window: [f64; 2],
    /// Added to a grip or place pose for the pose above it, which the tool comes from and lifts to.
    pub lift: Vec<f64>,
    /// Seconds the tool moves with the part while the gripper closes, and with the place while it opens.
    pub grip: f64,
    pub release: f64,
    /// The place pose, and the velocity of the belt it lies on (zero for a fixed place).
    pub place: Vec<f64>,
    pub place_velocity: Vec<f64>,
    /// The verdict `pick-tracking`: the most the tool may be from the part along the belt during a grip, m.
    pub tolerance: f64,
    /// How far along its belt the origin lies, m: 0 for a belt of its own, where a robot stands on a line's belt.
    #[serde(default)]
    pub at: f64,
    /// How the parts come and lie (`[conveyor.source]`); `None`: by `pitch` and `arrivals`, all on the grip pose.
    #[serde(default)]
    pub source: Option<PartSource>,
    /// Its place on a line, whose robots share the parts of a belt.
    #[serde(skip)]
    pub seat: Option<Seat>,
    /// The next part not yet picked or missed, counted from 0.
    pub(crate) next: u64,
    pub picked: u64,
    pub missed: u64,
}

/// One move of a pass, from `start` seconds after the pass began, for `duration`: the move `mv` plus the belt term from
/// `va` to `vb` (see the module).
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
struct Phase {
    start: f64,
    duration: f64,
    mv: Move,
    va: Vec<f64>,
    vb: Vec<f64>,
    /// A grip: the tool moves with the belt as it runs, in place of the belt term.
    track: Option<Track>,
}

/// The belt's own motion along `direction` from the absolute times `from` (one per axis, as the part is planned for),
/// at `speed` after a ramp of `ramp` seconds.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
struct Track {
    direction: Vec<f64>,
    from: Vec<f64>,
    speed: f64,
    ramp: f64,
}

/// How far a belt has run `t` seconds after its start, at `speed` after a ramp of `ramp` at a constant acceleration,
/// and its speed and acceleration then.
fn belt_motion(speed: f64, ramp: f64, t: f64) -> [f64; 3] {
    let t = t.max(0.0);
    if t < ramp {
        [speed * t * t / (2.0 * ramp), speed * t / ramp, speed / ramp]
    } else {
        [speed * (t - ramp / 2.0), speed, 0.0]
    }
}

impl Phase {
    fn at(&self, t: f64, pos: &mut [f64], vel: &mut [f64], acc: &mut [f64]) {
        let tt = self.duration;
        let t = t.clamp(0.0, tt);
        self.mv.at(t, pos, vel, acc);
        if let Some(track) = &self.track {
            for i in 0..pos.len() {
                let (d, from) = (track.direction[i], track.from[i]);
                let [s, v, a] = belt_motion(track.speed, track.ramp, from + t);
                pos[i] += d * (s - belt_motion(track.speed, track.ramp, from)[0]);
                vel[i] += d * v;
                acc[i] += d * a;
            }
            return;
        }
        let u = if tt > 0.0 { t / tt } else { 1.0 };
        let (g, h, dh) = (u * u * u - u * u * u * u / 2.0, 3.0 * u * u - 2.0 * u * u * u, 6.0 * u - 6.0 * u * u);
        for i in 0..pos.len() {
            let dv = self.vb[i] - self.va[i];
            pos[i] += self.va[i] * t + dv * tt * g;
            vel[i] += self.va[i] + dv * h;
            acc[i] += if tt > 0.0 { dv * dh / tt } else { 0.0 };
        }
    }
}

/// One pick and place, from rest to rest, beginning at the absolute time `start`.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct Pass {
    pub start: f64,
    phases: Vec<Phase>,
    /// The grip, from its start to its end, seconds after the pass began, and the part it grips.
    grip: (f64, f64),
    part: u64,
    /// When the gripper lets go, seconds after the pass began.
    release_end: f64,
}

impl Pass {
    pub fn duration(&self) -> f64 {
        self.phases.last().map_or(0.0, |p| p.start + p.duration)
    }

    /// Tool pose, velocity and acceleration `t` seconds after the pass began.
    pub fn at(&self, t: f64, pos: &mut [f64], vel: &mut [f64], acc: &mut [f64]) {
        let i = self.phases.partition_point(|p| p.start <= t).saturating_sub(1);
        let phase = &self.phases[i];
        phase.at(t - phase.start, pos, vel, acc);
    }

    /// Its start, and counted from there the start and the end of its grip, the end of its release and its own end.
    fn marks(&self) -> [f64; 5] {
        [self.start, self.grip.0, self.grip.1, self.release_end, self.duration()]
    }

    /// Whether the part is in the gripper `t` seconds after the pass began: from the end of the grip to the end of the
    /// release.
    pub fn holds(&self, t: f64) -> bool {
        t >= self.grip.1 && t < self.release_end
    }

    /// Whether the gripper is told to close then: from the start of the grip.
    pub fn closed(&self, t: f64) -> bool {
        t >= self.grip.0 && t < self.release_end
    }
}

/// What `Conveyor::plan` found.
pub enum Planned {
    Pass(Pass),
    /// Nothing to take before this time: on a line, whose robots before it have yet to decide, or whose next part is
    /// far off.
    Wait(f64),
    /// No part can be picked.
    Nothing,
}

impl Planned {
    pub fn pass(self) -> Option<Pass> {
        if let Self::Pass(pass) = self { Some(pass) } else { None }
    }
}

/// On a line a robot looks at the parts that reach its window within this time, s.
const LOOK_AHEAD: f64 = 5.0;

fn number(v: &toml::Value) -> Option<f64> {
    v.as_float().or_else(|| v.as_integer().map(|i| i as f64))
}

impl Conveyor {
    /// The conveyor of the config's `[conveyor]` table, for a tool of `axes` axes; `None` without the table or with
    /// `conveyor.enabled = false`.
    pub fn from_config(cfg: &Config, axes: usize) -> Result<Option<Self>> {
        if cfg.get("conveyor").is_err() || !cfg.bool("conveyor.enabled")? {
            return Ok(None);
        }
        let pose = |key: &str| -> Result<Vec<f64>> {
            let path = format!("conveyor.{key}");
            let v = cfg.f64s(&path)?;
            if v.len() == axes && v.iter().all(|x| x.is_finite()) { Ok(v) } else { Err(ConfigError::Invalid(path)) }
        };
        let unit = |key: &str| -> Result<Vec<f64>> {
            let v = pose(key)?;
            let norm = v.iter().map(|x| x * x).sum::<f64>().sqrt();
            if norm > 0.0 {
                Ok(v.iter().map(|x| x / norm).collect())
            } else {
                Err(ConfigError::Invalid(format!("conveyor.{key}")))
            }
        };
        let direction = unit("direction")?;
        let place_direction = unit("place_direction")?;
        let place_speed = cfg.non_negative("conveyor.place_speed_m_s")?;
        let window = cfg.f64s("conveyor.window_m")?;
        let length = cfg.positive("conveyor.length_m")?;
        if window.len() != 2 || !(0.0 <= window[0] && window[0] <= window[1] && window[1] <= length) {
            return Err(ConfigError::Invalid("conveyor.window_m".into()));
        }
        let pitch = cfg.positive("conveyor.pitch_s")?;
        let bad = || ConfigError::Invalid("conveyor.arrivals_s".into());
        let mut arrivals: Vec<f64> =
            cfg.array("conveyor.arrivals_s")?.iter().map(number).collect::<Option<_>>().ok_or_else(bad)?;
        arrivals.sort_by(f64::total_cmp);
        if arrivals.is_empty() || arrivals[0] < 0.0 || arrivals[arrivals.len() - 1] >= pitch {
            return Err(bad());
        }
        let source = PartSource::from_config(cfg, axes, pitch / arrivals.len() as f64)?;
        let mut conveyor = Self {
            direction,
            speed: cfg.non_negative("conveyor.speed_m_s")?,
            ramp: cfg.non_negative("conveyor.ramp_s")?,
            origin: pose("origin")?,
            length,
            pitch,
            arrivals,
            window: [window[0], window[1]],
            lift: pose("lift")?,
            grip: cfg.non_negative("conveyor.grip_s")?,
            release: cfg.non_negative("conveyor.release_s")?,
            place: pose("place")?,
            place_velocity: place_direction.iter().map(|d| d * place_speed).collect(),
            tolerance: cfg.positive("conveyor.tracking_tolerance_m")?,
            at: 0.0,
            source,
            seat: None,
            next: 0,
            picked: 0,
            missed: 0,
        };
        conveyor.look_ahead();
        Ok(Some(conveyor))
    }

    /// The times of the parts it may ask for next.
    fn look_ahead(&mut self) {
        let next = self.next;
        if let Some(source) = &mut self.source {
            source.ahead(next.saturating_sub(1), next + 65);
        }
    }

    /// Goes on where `old` was: its next part, and the parts it picked and missed.
    pub fn carry_on(&mut self, old: &Self) {
        (self.next, self.picked, self.missed) = (old.next, old.picked, old.missed);
        (self.at, self.seat) = (old.at, old.seat.clone());
        self.look_ahead();
    }

    /// How far the belt has run since the start at time `t`.
    pub fn belt(&self, t: f64) -> f64 {
        belt_motion(self.speed, self.ramp, t)[0]
    }

    /// The time at which the belt has run `s`; infinite on a belt that stands.
    fn belt_time(&self, s: f64) -> f64 {
        if self.speed <= 0.0 {
            return f64::INFINITY;
        }
        if s < self.speed * self.ramp / 2.0 {
            (2.0 * self.ramp * s / self.speed).sqrt()
        } else {
            s / self.speed + self.ramp / 2.0
        }
    }

    /// When part `k` passes the belt's start: the origin, but on a line.
    pub fn arrival(&self, k: u64) -> f64 {
        if let Some(source) = self.source.as_ref().filter(|s| s.random()) {
            return source.time(k);
        }
        let n = self.arrivals.len() as u64;
        (k / n) as f64 * self.pitch + self.arrivals[(k % n) as usize]
    }

    /// Parts a minute the belt brings.
    pub fn offered_per_minute(&self) -> f64 {
        60.0 * self.arrivals.len() as f64 / self.pitch
    }

    /// Where part `k` is along the belt at time `t`, from the origin (negative before it gets there).
    pub fn position(&self, k: u64, t: f64) -> f64 {
        self.belt(t) - self.belt(self.arrival(k)) - self.at
    }

    /// When part `k` has come `s` metres along the belt from its start.
    pub fn when(&self, k: u64, s: f64) -> f64 {
        self.belt_time(self.belt(self.arrival(k)) + s)
    }

    /// When part `k` is there to be gripped: on a belt of its own as it passes the origin, also where the belt stands.
    fn there(&self, k: u64) -> f64 {
        if self.at == 0.0 { self.arrival(k) } else { self.when(k, self.at) }
    }

    /// Where part `k` is placed: where its kind goes, else `place`.
    fn place_of(&self, k: u64) -> &[f64] {
        let Some(kind) = self.source.as_ref().and_then(|s| s.kind(k)) else { return &self.place };
        let own = self.seat.as_ref().and_then(|s| s.places.iter().find(|(name, _)| *name == kind.name));
        match own {
            Some((_, place)) => place,
            None if !kind.place.is_empty() => &kind.place,
            None => &self.place,
        }
    }

    /// The pose that grips part `k` at time `t`.
    pub fn part_pose(&self, k: u64, t: f64) -> Vec<f64> {
        let s = self.position(k, t);
        let on: Vec<f64> = self.origin.iter().zip(&self.direction).map(|(o, d)| o + d * s).collect();
        match &self.source {
            Some(source) => source.lies(k).iter().zip(on).map(|(l, p)| p + l).collect(),
            None => on,
        }
    }

    /// The parts on the belt at time `t` that are not in the gripper, with their positions along it: those not yet
    /// planned for, and the one of `pass` until its grip ends. What the scene draws.
    pub fn parts_on_belt(&self, t: f64, pass: Option<&Pass>) -> Vec<(u64, f64)> {
        let waiting = pass.filter(|p| t < p.start + p.grip.1).map(|p| p.part);
        waiting
            .into_iter()
            .chain((self.next..).take_while(|k| self.there(*k) <= t).take(64))
            .map(|k| (k, self.position(k, t)))
            .filter(|(_, s)| (0.0..=self.length).contains(s))
            .collect()
    }

    /// The next pass from `from` at rest at time `now`: for the first part that can be gripped inside the window, the
    /// parts before it counted as missed. A part the tool would grip before the window waits for it (the pass starts
    /// later); one it would grip beyond the window, or whose pass leaves `reachable`, is missed. `None` where a
    /// thousand parts in a row are missed: no part can be picked. Also while the belt is on its ramp. On a line the parts
    /// are shared (`plan_shared`); `within` says whether the machine at a pose reaches into the box of a zone.
    ///
    /// `shaping`, from the input shaper (`Controller::shaper_delays`): per axis how far its setpoint lags a plan at a
    /// constant speed, s, and how long after the plan it arrives, s; zeros without shaping. The pass is planned for the
    /// part that far ahead on each axis, so that the shaped setpoint meets it, and grip and release are longer by the
    /// span, so that the shaped setpoint is on the part for the whole grip.
    pub fn plan(
        &mut self,
        axes: &[AxisInfo],
        now: f64,
        from: &[f64],
        reachable: &dyn Fn(&[f64]) -> bool,
        within: &dyn Fn(&sim_core::Aabb, &[f64]) -> bool,
        shaping: &(Vec<f64>, f64),
    ) -> Planned {
        if let Some(seat) = self.seat.clone() {
            return self.plan_shared(&seat, axes, now, from, reachable, within, shaping);
        }
        for _ in 0..1000 {
            let k = self.next;
            self.next += 1;
            self.look_ahead();
            let Some(pass) = self.fitting(axes, k, now, from, reachable, shaping) else {
                self.missed += 1;
                continue;
            };
            self.picked += 1;
            return Planned::Pass(pass);
        }
        Planned::Nothing
    }

    /// `plan` within the machine's range, against its bodies at rest at each pose.
    pub fn plan_for(
        &mut self,
        machine: &dyn sim_core::Machine,
        now: f64,
        from: &[f64],
        shaping: &(Vec<f64>, f64),
    ) -> Planned {
        let reachable = |pose: &[f64]| crate::control::in_range(machine, pose);
        let within = |room: &sim_core::Aabb, pose: &[f64]| {
            let (mut state, mut torque) = (Vec::new(), vec![0.0; machine.motors().len()]);
            machine.equilibrium(pose, &mut state, &mut torque);
            crate::collision::Bodies::of(machine, &state).gap(room).is_some_and(|g| g.2 < 0.0)
        };
        self.plan(machine.axes(), now, from, &reachable, &within, shaping)
    }

    /// `pass_for`, where it grips part `k` before the end of the window and stays within `reachable`.
    fn fitting(
        &self,
        axes: &[AxisInfo],
        k: u64,
        earliest: f64,
        from: &[f64],
        reachable: &dyn Fn(&[f64]) -> bool,
        shaping: &(Vec<f64>, f64),
    ) -> Option<Pass> {
        let pass = self.pass_for(axes, k, earliest, from, shaping)?;
        let gripped = self.position(k, pass.start + pass.grip.1);
        let inside = gripped <= self.window[1] + 1e-9 && self.samples(&pass, 0.005).all(|(_, pose)| reachable(&pose));
        inside.then_some(pass)
    }

    /// The poses of a pass about every `every` seconds, with their times after its start.
    fn samples<'a>(&self, pass: &'a Pass, every: f64) -> impl Iterator<Item = (f64, Vec<f64>)> + 'a {
        let (samples, n) = ((pass.duration() / every).ceil() as usize, self.origin.len());
        let (mut vel, mut acc) = (vec![0.0; n], vec![0.0; n]);
        (0..=samples).map(move |i| {
            let (t, mut pos) = (pass.duration() * i as f64 / samples.max(1) as f64, vec![0.0; n]);
            pass.at(t, &mut pos, &mut vel, &mut acc);
            (t, pos)
        })
    }

    /// `plan` on a line: the first part this robot may take by the line's rule (`Board::turn`), of a kind it handles,
    /// that it can grip inside its window; the parts it cannot are left to the robots after it. A pass that reaches into
    /// a zone starts when the zone is free for as long as it is in there, one that places into a buffer so that it lets go
    /// once there is room. A machine under repair waits; one that takes from a buffer takes its next part.
    #[allow(clippy::too_many_arguments)]
    fn plan_shared(
        &mut self,
        seat: &Seat,
        axes: &[AxisInfo],
        now: f64,
        from: &[f64],
        reachable: &dyn Fn(&[f64]) -> bool,
        within: &dyn Fn(&sim_core::Aabb, &[f64]) -> bool,
        shaping: &(Vec<f64>, f64),
    ) -> Planned {
        let mut board = seat.lock();
        let there = match board.stands(seat.me, now) {
            Ok(there) => there,
            Err(until) => return Planned::Wait(until),
        };
        if board.robots[seat.me].from.is_some() {
            // The part lies at the grip pose from then on (`Line::set_up`).
            self.arrivals = vec![there];
            let Some((pass, stays, held)) = self.booked(seat, &board, axes, (0, now), from, reachable, within, shaping)
            else {
                return Planned::Nothing;
            };
            board.take(seat.me, 0, now, pass.marks(), held, stays);
            self.picked += 1;
            return Planned::Pass(pass);
        }
        let base = board.settle(seat.me, now, self);
        let mut wait = now + LOOK_AHEAD;
        for k in base.. {
            crate::analysis::check_cancelled();
            if let Some(source) = &mut self.source {
                // A part gripped now may have come long before the first that is still open.
                source.ahead(base.saturating_sub(1000), k + 1);
            }
            let reaches = self.when(k, self.at + self.window[0]);
            if reaches > now + LOOK_AHEAD {
                wait = wait.min(reaches - LOOK_AHEAD);
                break;
            }
            match board.turn(seat.me, k, now, self) {
                Turn::Gone => continue,
                Turn::Later(at) => {
                    wait = wait.min(at);
                    continue;
                }
                Turn::Mine => {}
            }
            let kind = self.source.as_ref().and_then(|s| s.kind(k));
            let handled = kind.is_none_or(|k| seat.places.is_empty() || seat.places.iter().any(|(n, _)| *n == k.name));
            let found =
                handled.then(|| self.booked(seat, &board, axes, (k, now), from, reachable, within, shaping)).flatten();
            let Some((pass, stays, held)) = found else {
                board.give_up(seat.me, k);
                continue;
            };
            if let Some(at) = board.sooner(seat.me, k, pass.start + pass.grip.0, now, self) {
                wait = wait.min(at);
                continue;
            }
            board.take(seat.me, k, now, pass.marks(), held, stays);
            self.picked += 1;
            return Planned::Pass(pass);
        }
        Planned::Wait(wait)
    }

    /// The pass for part `k` (`fitting`) no earlier than `now` that keeps out of the zones the others have booked and lets
    /// go of the part once there is room for it, with its own stays in the zones and how long it waits for the room, s.
    #[allow(clippy::too_many_arguments, clippy::type_complexity)]
    fn booked(
        &self,
        seat: &Seat,
        board: &Board,
        axes: &[AxisInfo],
        (k, now): (u64, f64),
        from: &[f64],
        reachable: &dyn Fn(&[f64]) -> bool,
        within: &dyn Fn(&sim_core::Aabb, &[f64]) -> bool,
        shaping: &(Vec<f64>, f64),
    ) -> Option<(Pass, Vec<(usize, [f64; 2])>, f64)> {
        let (mut earliest, mut held) = (now, 0.0);
        // Each time a zone is taken the pass starts later, at most once for each stay in it that is booked.
        for _ in 0..100 {
            let pass = self.fitting(axes, k, earliest, from, reachable, shaping)?;
            let full = board.room(seat.me) - (pass.start + pass.release_end);
            if full > 1e-9 {
                earliest = pass.start + full;
                held += full;
                continue;
            }
            let stays: Vec<(usize, [f64; 2])> = seat
                .zones
                .iter()
                .filter_map(|(zone, room)| {
                    let mut stay: Option<[f64; 2]> = None;
                    for (t, _) in self.samples(&pass, 0.01).filter(|(_, pose)| within(room, pose)) {
                        stay = Some([stay.map_or(t, |s| s[0]), t]);
                    }
                    // The machine lags its plan by some milliseconds, and the samples lie 10 ms apart.
                    stay.map(|[a, b]| (*zone, [pass.start + a - 0.02, pass.start + b + 0.03]))
                })
                .collect();
            match board.taken_until(seat.me, &stays) {
                None => return Some((pass, stays, held)),
                Some(later) => earliest = pass.start + later,
            }
        }
        None
    }

    /// The pass for part `k`, starting no earlier than `earliest`, and later where the grip would begin before the
    /// window or before the part has arrived.
    fn pass_for(
        &self,
        axes: &[AxisInfo],
        k: u64,
        earliest: f64,
        from: &[f64],
        shaping: &(Vec<f64>, f64),
    ) -> Option<Pass> {
        let build = |t0: f64| self.build(axes, k, t0, from, shaping);
        let mut pass = build(earliest)?;
        let grip_at = |p: &Pass| p.start + p.grip.0;
        if self.position(k, grip_at(&pass)) < self.window[0] {
            if self.speed <= 0.0 {
                return None;
            }
            // Wait: by the time the part reaches the window's start, a pass started then grips it inside.
            let (mut lo, mut hi) = (earliest, self.belt_time(self.window[0] + self.belt(self.arrival(k)) + self.at));
            let mut found = build(hi)?;
            for _ in 0..50 {
                let mid = 0.5 * (lo + hi);
                match build(mid) {
                    Some(p) if self.position(k, grip_at(&p)) >= self.window[0] => (hi, found) = (mid, p),
                    _ => lo = mid,
                }
            }
            pass = found;
        }
        // On a belt that stands the part is gripped once it is there.
        let early = self.there(k) - grip_at(&pass);
        if early > 0.0 {
            pass = build(pass.start + early)?;
        }
        Some(pass)
    }

    /// The phases of a pass for part `k` starting at `t0` from `from` at rest: to above the part, down onto it, the
    /// grip, up, to above the place, down, the release, up, and, onto a moving place, to rest above the place. With
    /// `shaping` (see `plan`) the part is planned for that far ahead on each axis, grip and release are longer by the
    /// span, and the grip counts from the span on.
    fn build(&self, axes: &[AxisInfo], k: u64, t0: f64, from: &[f64], shaping: &(Vec<f64>, f64)) -> Option<Pass> {
        let n = from.len();
        let (lead, settle) = (&shaping.0, shaping.1);
        let (zero, placed) = (vec![0.0; n], self.place_velocity.clone());
        let place = self.place_of(k);
        // Where the camera has the part, which the pass goes to.
        let seen = self.source.as_ref().map(|s| s.seen(k)).unwrap_or_default();
        let plus = |a: &[f64], b: &[f64]| -> Vec<f64> { a.iter().zip(b).map(|(x, y)| x + y).collect() };
        let minus = |a: &[f64], b: &[f64]| -> Vec<f64> { a.iter().zip(b).map(|(x, y)| x - y).collect() };
        let times = |s: f64| -> Vec<f64> { (0..n).map(|i| t0 + s + lead.get(i).copied().unwrap_or(0.0)).collect() };
        // The part's pose and velocity `s` seconds into the pass, each axis its lead ahead.
        let part = |s: f64| -> (Vec<f64>, Vec<f64>) {
            let at = times(s);
            let on = |i: usize| self.origin[i] + self.direction[i] * self.position(k, at[i]);
            let pos = (0..n).map(|i| seen.get(i).map_or(on(i), |by| on(i) + by)).collect();
            let vel = (0..n).map(|i| self.direction[i] * belt_motion(self.speed, self.ramp, at[i])[1]).collect();
            (pos, vel)
        };
        let part = &part;
        // Whether the belt still speeds up `s` seconds into the pass on some axis.
        let ramping = |s: f64| self.speed > 0.0 && times(s).iter().any(|t| *t < self.ramp);
        let mut phases: Vec<Phase> = Vec::new();
        let mut at = from.to_vec();
        let mut t = 0.0;
        // A phase from where the last ended, with `va`, to a target that is at `target(T)` with the velocity there after
        // T seconds; `dwell` for a phase of a fixed time that stays with `va`, or with `track` along the belt.
        let mut add = |at: &mut Vec<f64>,
                       t: &mut f64,
                       va: &[f64],
                       target: &dyn Fn(f64) -> (Vec<f64>, Vec<f64>),
                       dwell: Option<(f64, Option<Track>)>|
         -> Option<Vec<f64>> {
            let (duration, mv, vb, track) = match dwell {
                Some((d, track)) => {
                    // The velocity it ends with: the belt's then along a track, else `va` as it is.
                    let vb = match &track {
                        Some(track) => (0..n)
                            .map(|i| track.direction[i] * belt_motion(track.speed, track.ramp, track.from[i] + d)[1])
                            .collect(),
                        None => va.to_vec(),
                    };
                    (d, Move::new(at, at, axes), vb, track)
                }
                None => {
                    let (duration, mv, vb) = intercept_moving(axes, at, va, target)?;
                    (duration, mv, vb, None)
                }
            };
            let phase = Phase { start: *t, duration, mv, va: va.to_vec(), vb: vb.clone(), track };
            let (mut pos, mut vel, mut acc) = (vec![0.0; n], vec![0.0; n], vec![0.0; n]);
            phase.at(duration, &mut pos, &mut vel, &mut acc);
            *at = pos;
            *t += duration;
            phases.push(phase);
            // The velocity as given, not as the phase sums it up: a rounding off it would take the next phase off the
            // intercept's closed form for a tool already moving with its target.
            Some(vb)
        };
        // A target at `pose` now moving with `v`.
        let steady = |pose: Vec<f64>, v: Vec<f64>| {
            move |tt: f64| -> (Vec<f64>, Vec<f64>) {
                let p = pose.iter().zip(&v).map(|(p, v)| p + v * tt).collect();
                (p, v.clone())
            }
        };
        let lift = self.lift.clone();
        // Onto the part: where it is after T while the belt speeds up, else at its speed (the intercept in closed form,
        // as `intercept` has it).
        let now = t;
        let above = move |tt: f64| {
            let (p, v) = part(now + tt);
            (plus(&p, &lift), v)
        };
        let va = if ramping(t) {
            add(&mut at, &mut t, &zero, &above, None)?
        } else {
            let (p, v) = above(0.0);
            add(&mut at, &mut t, &zero, &steady(p, v), None)?
        };
        // Down from where the tool met the part, as at the place: the part's pose to rounding. Its pose computed anew
        // differs from there by rounding, which a move of no lift made a move of microseconds (the S-curve of a
        // 1e-16 m step takes (1e-16 / 2 j)^(1/3) * 4 = 2 us), shifting the grip by that.
        let on_part = minus(&at, &self.lift);
        let va = if ramping(t) {
            let (base, start) = (on_part.clone(), part(t).0);
            let now = t;
            let down = move |tt: f64| {
                let (p, v) = part(now + tt);
                (base.iter().zip(&p).zip(&start).map(|((b, p), s)| b + p - s).collect(), v)
            };
            add(&mut at, &mut t, &va, &down, None)?
        } else {
            add(&mut at, &mut t, &va, &steady(on_part, va.clone()), None)?
        };
        let grip_start = t;
        // Along the belt as it runs while it speeds up; after, at its speed as the belt term has it.
        let track = ramping(t).then(|| Track {
            direction: self.direction.clone(),
            from: times(t),
            speed: self.speed,
            ramp: self.ramp,
        });
        let va = add(&mut at, &mut t, &va, &steady(vec![], vec![]), Some((self.grip + settle, track)))?;
        let grip_end = t;
        let up = plus(&at, &self.lift);
        let va = add(&mut at, &mut t, &va, &steady(up, va.clone()), None)?;
        let va = add(&mut at, &mut t, &va, &steady(plus(place, &self.lift), placed.clone()), None)?;
        let down = minus(&at, &self.lift);
        let va = add(&mut at, &mut t, &va, &steady(down, placed.clone()), None)?;
        let va = add(&mut at, &mut t, &va, &steady(vec![], vec![]), Some((self.release + settle, None)))?;
        let release_end = t;
        let up = plus(&at, &self.lift);
        let va = add(&mut at, &mut t, &va, &steady(up, placed.clone()), None)?;
        if placed.iter().any(|v| *v != 0.0) {
            add(&mut at, &mut t, &va, &steady(plus(place, &self.lift), zero.clone()), None)?;
        }
        Some(Pass { start: t0, phases, grip: (grip_start + settle, grip_end), part: k, release_end })
    }

    /// The part in the gripper's grip at time `t` of `pass` (from the grip's start to its end): its pose.
    pub fn gripping(&self, pass: &Pass, t: f64) -> Option<Vec<f64>> {
        // In absolute time: `t - start` of a time `start + grip.0` can round to below `grip.0`.
        (t >= pass.start + pass.grip.0 && t <= pass.start + pass.grip.1).then(|| self.part_pose(pass.part, t))
    }
}

/// The shortest time T in which the tool, at `from` with velocity `va`, meets a target that is at `target` now and
/// moves with `vb`, arriving with its velocity: T, and the move to Q = target + T (vb - va) / 2 that the belt term goes
/// on top of (see the module). Searched by bisection on T, since the move's limits depend on T; at once where
/// `va == vb`. `None` where no T up to 1000 s fits, or the belt term alone breaks an axis's limits.
pub fn intercept(axes: &[AxisInfo], from: &[f64], va: &[f64], target: &[f64], vb: &[f64]) -> Option<(f64, Move)> {
    intercept_with(axes, from, va, &|_| (target.to_vec(), vb.to_vec())).map(|(t, mv, _)| (t, mv))
}

/// `intercept` for a target that is at `target(T)` with the velocity there after T seconds (a part on a belt that still
/// speeds up): T, the move, and the target's velocity at T. The move goes to Q = target(T) - T (va + vb(T)) / 2.
pub fn intercept_moving(
    axes: &[AxisInfo],
    from: &[f64],
    va: &[f64],
    target: &dyn Fn(f64) -> (Vec<f64>, Vec<f64>),
) -> Option<(f64, Move, Vec<f64>)> {
    // `intercept_with` goes to X + T (vb - va) / 2; for Q = target(T) - T (va + vb) / 2 that is X = target(T) - T vb.
    let shifted = |t: f64| {
        let (pos, vb) = target(t);
        (pos.iter().zip(&vb).map(|(p, b)| p - t * b).collect(), vb)
    };
    if target(0.0).1 == va && target(1.0).1 == va {
        // Moving with the tool already: the plain intercept.
        let (pos, vb) = target(0.0);
        return intercept(axes, from, va, &pos, &vb).map(|(t, mv)| (t, mv, vb));
    }
    intercept_with(axes, from, va, &shifted)
}

/// The search of `intercept`: for T, `target(T)` gives X and vb, and the move goes to Q = X + T (vb - va) / 2 (for a
/// steady target X is where it is now; with `va == vb`, T is infinite).
fn intercept_with(
    axes: &[AxisInfo],
    from: &[f64],
    va: &[f64],
    target: &dyn Fn(f64) -> (Vec<f64>, Vec<f64>),
) -> Option<(f64, Move, Vec<f64>)> {
    let fits = |t: f64| -> Option<Move> {
        let (target, vb) = target(t);
        let reduced: Vec<AxisInfo> = axes
            .iter()
            .enumerate()
            .map(|(i, a)| {
                let dv = (vb[i] - va[i]).abs();
                let blend = |limit: f64| if dv > 0.0 { limit } else { 0.0 };
                AxisInfo {
                    max_vel: a.max_vel - va[i].abs().max(vb[i].abs()),
                    max_acc: a.max_acc - blend(1.5 * dv / t),
                    max_jerk: a.max_jerk - blend(6.0 * dv / (t * t)),
                    ..a.clone()
                }
            })
            .collect();
        if reduced.iter().any(|a| a.max_vel <= 0.0 || a.max_acc <= 0.0 || a.max_jerk <= 0.0) {
            return None;
        }
        // Where the velocities agree the shift is none, also for the T = infinity of `va == vb`.
        let q: Vec<f64> =
            (0..from.len()).map(|i| target[i] + if vb[i] == va[i] { 0.0 } else { t * (vb[i] - va[i]) / 2.0 }).collect();
        let mv = Move::new(from, &q, &reduced);
        (mv.duration() <= t).then_some(mv)
    };
    let vb = |t: f64| target(t).1;
    if va == vb(f64::INFINITY) && va == vb(0.0) {
        // The belt term moves at a constant velocity: the move takes its own time, which then is T.
        let mv = fits(f64::INFINITY)?;
        return Some((mv.duration(), mv, va.to_vec()));
    }
    let mut hi = 1e-3;
    while fits(hi).is_none() {
        hi *= 2.0;
        if hi > 1000.0 {
            return None;
        }
    }
    let mut lo = hi / 2.0;
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if fits(mid).is_some() { hi = mid } else { lo = mid }
    }
    Some((hi, fits(hi)?, vb(hi)))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn axis(max_vel: f64, max_acc: f64, max_jerk: f64) -> AxisInfo {
        AxisInfo { id: "x", key: "", unit: "m", min: -10.0, max: 10.0, max_vel, max_acc, max_jerk }
    }

    /// A belt along the one axis at 0.5 m/s, a part every 2 s, the window from 0.5 to 1.0 m, the place at -0.5 m.
    fn conveyor() -> Conveyor {
        let cfg = Config::parse(
            "format_version = 1\n[conveyor]\nenabled = true\ndirection = [1.0]\nspeed_m_s = 0.5\nramp_s = 0.0\n\
             origin = [0.0]\n\
             length_m = 2.0\npitch_s = 2.0\narrivals_s = [0.0]\nwindow_m = [0.5, 1.0]\nlift = [0.0]\ngrip_s = 0.1\n\
             release_s = 0.1\nplace = [-0.5]\nplace_direction = [1.0]\nplace_speed_m_s = 0.0\n\
             tracking_tolerance_m = 0.001\n",
        )
        .unwrap();
        Conveyor::from_config(&cfg, 1).unwrap().unwrap()
    }

    /// No input shaping.
    fn none() -> (Vec<f64>, f64) {
        (vec![0.0], 0.0)
    }

    /// The intercept against the closed form of a trapezoidal move (jerk so high that the S-curve is one). The tool at
    /// 0 at rest meets a part at D0 = 1 m moving at v = 0.5 m/s, with v_max = 2 m/s and a = 20 m/s^2. The move goes to
    /// D = D0 + v T / 2 with v' = v_max - v = 1.5 m/s and a' = a - 1.5 v / T, so with cruise T = D / v' + v' / a', which
    /// is the quadratic a alpha T^2 - (alpha c + a beta + v') T + beta c = 0, alpha = 1 - v / (2 v'), beta = D0 / v',
    /// c = 1.5 v: T = 0.89395 s.
    #[test]
    fn the_intercept_of_a_trapezoidal_move_is_the_closed_form() {
        let (vm, a, v, d0): (f64, f64, f64, f64) = (2.0, 20.0, 0.5, 1.0);
        let vp = vm - v;
        let (alpha, beta, c) = (1.0 - v / (2.0 * vp), d0 / vp, 1.5 * v);
        let (qa, qb, qc) = (a * alpha, alpha * c + a * beta + vp, beta * c);
        let expected = (qb + (qb * qb - 4.0 * qa * qc).sqrt()) / (2.0 * qa);
        assert!((expected - 0.89395).abs() < 1e-4, "{expected}");
        let (t, mv) = intercept(&[axis(vm, a, 1e9)], &[0.0], &[0.0], &[d0], &[v]).unwrap();
        assert!((t - expected).abs() < 1e-5, "{t} against {expected}");
        // The move ends where the part is less what the belt term covers, v T / 2.
        let (mut p, mut vel, mut acc) = ([0.0], [0.0], [0.0]);
        mv.at(f64::INFINITY, &mut p, &mut vel, &mut acc);
        assert!((p[0] - (d0 + v * t / 2.0)).abs() < 1e-12);
    }

    /// The tool meets the part where it is, with its speed, and stays within the axis's limits on the way.
    #[test]
    fn the_tool_arrives_on_the_part_with_the_belts_speed_within_its_limits() {
        let ax = [axis(2.0, 20.0, 400.0)];
        let (t, mv) = intercept(&ax, &[0.0], &[0.0], &[0.3], &[0.5]).unwrap();
        let phase = Phase { start: 0.0, duration: t, mv, va: vec![0.0], vb: vec![0.5], track: None };
        let (mut p, mut v, mut a) = ([0.0], [0.0], [0.0]);
        for i in 0..=1000 {
            phase.at(t * i as f64 / 1000.0, &mut p, &mut v, &mut a);
            assert!(v[0].abs() <= 2.0 + 1e-9 && a[0].abs() <= 20.0 + 1e-9, "{v:?} {a:?}");
        }
        phase.at(t, &mut p, &mut v, &mut a);
        assert!((p[0] - (0.3 + 0.5 * t)).abs() < 1e-9 && (v[0] - 0.5).abs() < 1e-12 && a[0].abs() < 1e-12);
    }

    /// During the grip the plan moves with the belt: its speed along the belt is the belt's, 0.5 m/s, and it is on the
    /// part.
    #[test]
    fn during_the_grip_the_plan_moves_with_the_part() {
        let mut c = conveyor();
        let pass = c.plan(&[axis(2.0, 20.0, 400.0)], 0.0, &[-0.5], &|_| true, &|_, _| false, &none()).pass().unwrap();
        let (mut p, mut v, mut a) = ([0.0], [0.0], [0.0]);
        for i in 0..=10 {
            let t = pass.grip.0 + (pass.grip.1 - pass.grip.0) * i as f64 / 10.0;
            pass.at(t, &mut p, &mut v, &mut a);
            assert!((v[0] - 0.5).abs() < 1e-9, "{v:?}");
            let part = c.gripping(&pass, pass.start + t).unwrap();
            assert!((p[0] - part[0]).abs() < 1e-9, "{} against {}", p[0], part[0]);
        }
        // Part 0 passes the origin at 0 and is gripped as it reaches the window's start, 0.5 m on: 1 s in.
        assert!((pass.start + pass.grip.0 - 1.0).abs() < 1e-6, "{}", pass.start + pass.grip.0);
        assert_eq!((c.picked, c.missed), (1, 0));
    }

    /// A part the tool cannot grip before it leaves the window is missed. Parts pass the origin at 0, 2, 4 and 6 s; at
    /// 5 s, where the tool starts from -0.5 m, they are 2.5, 1.5, 0.5 and -0.5 m along the belt. The window ends at
    /// 1.0 m: parts 0 and 1 are missed. Part 2 is met after T = D / v' + v' / a' + a' / j' with D = 1 + 0.25 T,
    /// v' = 1.5 m/s, a' = 20 - 0.75 / T, j' = 400 - 3 / T^2: T = 0.9518 s, so the grip ends 1.0518 s on, with the part
    /// at 0.5 + 0.5 * 1.0518 = 1.026 m, beyond the window: missed too (without the jerk limit, T = 0.894 s would grip it
    /// at 0.997 m). Part 3 is waited for at the window's start and picked inside it.
    #[test]
    fn a_part_beyond_the_window_counts_as_missed() {
        let mut c = conveyor();
        let pass = c.plan(&[axis(2.0, 20.0, 400.0)], 5.0, &[-0.5], &|_| true, &|_, _| false, &none()).pass().unwrap();
        assert_eq!((pass.part, c.missed, c.picked), (3, 3, 1));
        let s = c.position(pass.part, pass.start + pass.grip.1);
        assert!((0.5..=1.0).contains(&s), "{s}");
        assert!((c.position(pass.part, pass.start + pass.grip.0) - 0.5).abs() < 1e-6);
    }

    /// A pass whose path leaves what the machine reaches is not run: its part counts as missed too.
    #[test]
    fn a_part_out_of_reach_counts_as_missed() {
        let mut c = conveyor();
        // Nothing at or behind -0.4 m is reachable, and the place at -0.5 m lies there: no part can be placed. Every
        // part is missed, and after a thousand in a row the planner gives up.
        assert!(
            c.plan(&[axis(2.0, 20.0, 400.0)], 0.0, &[-0.5], &|p: &[f64]| p[0] > -0.4, &|_, _| false, &none())
                .pass()
                .is_none()
        );
        assert_eq!((c.picked, c.missed), (0, 1000));
    }

    /// A pick while the belt still speeds up: a ramp of 4 s to 0.5 m/s, so the belt has run 0.5 t^2 / 8 m after t s.
    /// Part 0 enters at 0 and reaches the window's start, 0.5 m, at t = sqrt 8 = 2.828 s, inside the ramp; the pass
    /// waits for it there. Through the grip the plan is on the part with its speed then, 0.5 t / 4 m/s (0.354 m/s at the
    /// grip's start), within the axis's limits on the whole pass.
    #[test]
    fn a_pick_during_the_belts_ramp_meets_the_part() {
        let mut c = conveyor();
        c.ramp = 4.0;
        let ax = [axis(2.0, 20.0, 400.0)];
        let pass = c.plan(&ax, 0.0, &[-0.5], &|_| true, &|_, _| false, &none()).pass().unwrap();
        let grip = pass.start + pass.grip.0;
        assert!((grip - 8f64.sqrt()).abs() < 1e-6 && pass.start + pass.grip.1 < c.ramp, "{grip}");
        let (mut p, mut v, mut a) = ([0.0], [0.0], [0.0]);
        for i in 0..=20 {
            let t = pass.grip.0 + (pass.grip.1 - pass.grip.0) * i as f64 / 20.0;
            pass.at(t, &mut p, &mut v, &mut a);
            let now = pass.start + t;
            assert!((p[0] - c.part_pose(pass.part, now)[0]).abs() < 1e-9, "{} against the part at {now} s", p[0]);
            // The belt's acceleration, 0.5 / 4 m/s^2, until the grip's end, where the lift begins without it.
            assert!((v[0] - 0.5 * now / 4.0).abs() < 1e-9 && ((a[0] - 0.125).abs() < 1e-9 || i == 20), "{v:?} {a:?}");
        }
        for i in 0..=4000 {
            pass.at(pass.duration() * i as f64 / 4000.0, &mut p, &mut v, &mut a);
            assert!(v[0].abs() <= 2.0 + 1e-9 && a[0].abs() <= 20.0 + 1e-9, "{v:?} {a:?}");
        }
        assert_eq!((c.picked, c.missed), (1, 0));
    }

    /// The gripper on the shaped time. A ZVD shaper of a 25 Hz mode puts the setpoint at a quarter, a half and a quarter
    /// of the plan now, 20 ms and 40 ms ago: at a constant speed it lags by the mean, 20 ms, and it has left the plan
    /// before only 40 ms on. Planned without it, the shaped tool trails the part through the grip by 0.5 m/s * 20 ms =
    /// 10 mm. Planned for it (the part 20 ms ahead, grip and release 40 ms longer), the shaped setpoint is on the part
    /// for the whole grip of 0.1 s, and the gripper holds the part from its end.
    #[test]
    fn the_gripper_closes_on_the_shaped_time() {
        let zvd = [(0.0, 0.25), (0.02, 0.5), (0.04, 0.25)];
        let shaped = |pass: &Pass, t: f64| {
            let (mut p, mut v, mut a) = ([0.0], [0.0], [0.0]);
            zvd.iter()
                .map(|(delay, w)| {
                    pass.at(t - delay, &mut p, &mut v, &mut a);
                    w * p[0]
                })
                .sum::<f64>()
        };
        let ax = [axis(2.0, 20.0, 400.0)];
        let mut plain = conveyor();
        let pass = plain.plan(&ax, 0.0, &[-0.5], &|_| true, &|_, _| false, &none()).pass().unwrap();
        let t = pass.grip.1 - 0.01;
        let behind = plain.part_pose(pass.part, pass.start + t)[0] - shaped(&pass, t);
        assert!((behind - 0.01).abs() < 1e-9, "{behind}");

        let mut c = conveyor();
        let pass = c.plan(&ax, 0.0, &[-0.5], &|_| true, &|_, _| false, &(vec![0.02], 0.04)).pass().unwrap();
        assert!((pass.grip.1 - pass.grip.0 - 0.1).abs() < 1e-12, "{:?}", pass.grip);
        for i in 0..=20 {
            let t = pass.grip.0 + (pass.grip.1 - pass.grip.0) * i as f64 / 20.0;
            let off = shaped(&pass, t) - c.part_pose(pass.part, pass.start + t)[0];
            assert!(off.abs() < 1e-9, "{off} at {t} s");
            assert!(c.gripping(&pass, pass.start + t).is_some() && !pass.holds(t - 1e-9) || i == 20);
        }
        assert!(pass.holds(pass.grip.1) && !pass.holds(pass.grip.0));
    }
}
