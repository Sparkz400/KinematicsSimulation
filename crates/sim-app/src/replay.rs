//! Scenes on the way to the screen: the simulation tells one every few milliseconds of simulated time, the screen draws at
//! moments of its own, so what it draws is mixed between the two scenes around its moment (`Scene::between`). Live it draws
//! a little behind the newest scene, at a steady pace (`Pace`); the timeline replays what was recorded the same way.

use crate::session::Event;
use sim_core::{Part, Scene};
use std::collections::VecDeque;

/// Scenes in the order of time, each with its simulated time in the machine's clock, s.
pub type Scenes = VecDeque<(f64, Scene)>;

/// At most so many scenes are recorded, spread evenly over the scopes' window.
pub const RECORDED: usize = 1000;
/// And at most so many parts in all of them together, some 100 MB: a line of several machines has fewer scenes, further
/// apart.
const RECORDED_PARTS: usize = 100_000_000 / std::mem::size_of::<Part>();

/// So many scenes back from the newest are kept for the live view.
const LIVE: usize = 32;

/// Takes a scene into the live view's few.
pub fn arrive(live: &mut Scenes, time: f64, scene: Scene) {
    // Time running again from the start is another run: its scenes do not follow.
    if live.back().is_some_and(|(t, _)| *t > time) {
        live.clear();
    }
    // Paused, the same moment arrives again, perhaps drawn otherwise (its deflections larger).
    if live.back().is_some_and(|(t, _)| *t == time) {
        live.pop_back();
    }
    live.push_back((time, scene));
    live.drain(..live.len().saturating_sub(LIVE));
}

/// Records a scene for the timeline, over `window` seconds: not where it would stand closer to the last than the bounds
/// allow, however often it is called.
pub fn record(recorded: &mut Scenes, time: f64, scene: &Scene, window: f64) {
    if recorded.back().is_some_and(|(t, _)| *t > time) {
        recorded.clear();
    }
    let most = RECORDED.min(RECORDED_PARTS / scene.parts.len().max(1)).max(2);
    // The simulation tells a scene at its whole steps only: one that comes a hair early is taken.
    let step = 0.99 * window / most as f64;
    if recorded.back().is_none_or(|(t, _)| time - *t >= step) {
        recorded.push_back((time, scene.clone()));
    }
    let old = recorded.partition_point(|(t, _)| *t < time - window);
    recorded.drain(..old.max(recorded.len().saturating_sub(most)));
}

/// The scene at `time`, mixed between the two around it; the first or the last beyond them.
pub fn at(scenes: &Scenes, time: f64) -> Option<Scene> {
    let after = scenes.partition_point(|(t, _)| *t <= time);
    let Some((t0, before)) = after.checked_sub(1).and_then(|i| scenes.get(i)) else {
        return scenes.front().map(|(_, scene)| scene.clone());
    };
    let Some((t1, next)) = scenes.get(after).filter(|_| time > *t0) else { return Some(before.clone()) };
    // In the scenes' own clocks: a compared run's is another than the machine's.
    let own = before.time + (next.time - before.time) * (time - t0) / (t1 - t0);
    Some(Scene { time, ..before.between(next, own) })
}

/// The moment the live view draws: it goes on evenly though the scenes arrive in jerks, some `BEHIND` behind them.
#[derive(Debug, Default, Clone, Copy)]
pub struct Pace {
    time: Option<f64>,
    newest: f64,
    /// Simulated seconds per second of the screen's, as the newest scenes come.
    rate: f64,
    /// How long no scene has come, and the longest wait for one of late, s of the screen's.
    waited: f64,
    gap: f64,
}

/// How far behind the newest scene the live view draws at least, s of the screen's: two scenes and a frame. Where they come
/// further apart (a slowed run's steps, a busy computer) it is one and a half times that, at most `BEHIND_MOST`.
const BEHIND: f64 = 0.025;
const BEHIND_MOST: f64 = 0.5;

impl Pace {
    /// A frame `dt` later: the moment to draw, `newest` being the newest scene's and `speed` what the run is asked to go at,
    /// 0 when paused.
    pub fn step(&mut self, newest: f64, dt: f64, speed: f64) -> f64 {
        let came = newest - self.newest;
        self.newest = newest;
        self.waited += dt;
        if came > 0.0 {
            self.gap = self.waited.max(self.gap * (1.0 - self.waited).max(0.0));
            self.waited = 0.0;
        }
        let behind = (1.5 * self.gap).clamp(BEHIND, BEHIND_MOST);
        // Slowed down it goes slowly at once, not only when the scenes have shown it.
        self.rate = self.rate.min(speed);
        let time = match self.time {
            // Stopped: to where it stopped, soon.
            Some(t) if speed == 0.0 && t <= newest => {
                self.rate = 0.0;
                if newest - t < 1e-5 { newest } else { t + (newest - t) * (dt / 0.03).min(1.0) }
            }
            Some(t)
                if t <= newest
                    && self.rate > 0.0
                    && newest - t < 10.0 * behind * self.rate.max(came / dt.max(1e-3)) =>
            {
                self.rate += (came / dt.max(1e-6) - self.rate) * (dt / (5.0 * behind).max(0.5)).min(1.0);
                self.rate = self.rate.min(speed);
                let target = newest - behind * self.rate;
                (t + self.rate * dt + (target - t) * (dt / (4.0 * behind).max(0.4)).min(1.0)).clamp(t, newest)
            }
            before => {
                self.rate = if came > 0.0 { (came / dt.max(1e-3)).min(speed) } else { 0.0 };
                before.filter(|t| *t <= newest).map_or(newest, |t| (newest - behind * self.rate).max(t))
            }
        };
        self.time = Some(time);
        time
    }
}

/// When a run took its commands and where its tool was: what two runs side by side, each on a thread and a clock of its
/// own, are put in step and compared by.
#[derive(Debug, Default, Clone)]
pub struct Track {
    /// When it took the last command, in its own clock.
    taken: Option<f64>,
    /// When it last came to the cycle's second segment (the first again, where there is one alone): from there on two runs
    /// are at the same place of the cycle, wherever each came from to its first.
    pass: Option<f64>,
    segment: Option<usize>,
    tools: VecDeque<(f64, [f64; 3])>,
}

/// Between two places of the tool further apart in time than this, s, it is not told where it was.
const TOLD: f64 = 0.02;

impl Track {
    /// What the run tells; its tool's places are kept for `window` seconds.
    pub fn take(&mut self, event: &Event, window: f64) {
        match event {
            Event::Taken(time) => (self.taken, self.pass, self.segment) = (Some(*time), None, None),
            Event::Segment(next, time) => {
                if *next == Some(1) || (*next == Some(0) && self.segment == Some(0)) {
                    self.pass = Some(*time);
                }
                self.segment = *next;
            }
            // Every millisecond: scenes alone come 20 ms apart on a busy computer, where the cubic is 0.1 mm off.
            Event::Sample(row, Some(at)) => self.tool_was(row[0], *at, window),
            Event::Scene(scene, Some(at)) => self.tool_was(scene.time, *at, window),
            _ => {}
        }
    }

    fn tool_was(&mut self, time: f64, at: [f64; 3], window: f64) {
        while self.tools.back().is_some_and(|(t, _)| *t > time - 1e-9) {
            self.tools.pop_back();
        }
        self.tools.push_back((time, at));
        let old = self.tools.partition_point(|(t, _)| *t < time - window);
        self.tools.drain(..old);
    }

    pub fn taken(&self) -> Option<f64> {
        self.taken
    }

    pub fn cycling(&self) -> bool {
        self.segment.is_some()
    }

    /// How far this run's clock is ahead of the `other`'s, `about` so far, and whether that is as good as it gets: by the
    /// same place of the cycle, else by the command both took within half a second.
    pub fn ahead_of(&self, other: &Self, about: f64) -> Option<(f64, bool)> {
        if let (Some(a), Some(b)) = (self.pass, other.pass) {
            return Some((a - b, true));
        }
        let ahead = self.taken? - other.taken?;
        ((ahead - about).abs() < 0.5).then_some((ahead, false))
    }

    /// Where the tool was at `time`, by the cubic through the four places told around it: a straight line between two 5 ms
    /// apart cuts a corner of a dt^2 / 8 = 0.16 mm at 50 m/s2, as much as the effects do.
    pub fn tool_at(&self, time: f64) -> Option<[f64; 3]> {
        let after = self.tools.partition_point(|(t, _)| *t < time);
        let near = |i: usize| self.tools.get(i).filter(|(t, _)| (t - time).abs() < 1e-9).map(|p| p.1);
        if let Some(at) = near(after).or_else(|| near(after.checked_sub(1)?)) {
            return Some(at);
        }
        let (before, next) = (self.tools.get(after.checked_sub(1)?)?.0, self.tools.get(after)?.0);
        if next - before > TOLD {
            return None;
        }
        let around: Vec<_> = self.tools.range(after.saturating_sub(2)..(after + 2).min(self.tools.len())).collect();
        let mut at = [0.0; 3];
        for (i, (t, p)) in around.iter().enumerate() {
            let others = around.iter().enumerate().filter(|(k, _)| *k != i);
            let share: f64 = others.map(|(_, (u, _))| (time - u) / (t - u)).product();
            (0..3).for_each(|c| at[c] += share * p[c]);
        }
        Some(at)
    }
}

/// How much of a mark on a turning part is seen when it went so many turns since the last picture: a bar looks the same
/// after half a turn, so from a quarter on it would seem to stand or turn back, as a wheel does in a film. It fades out
/// before.
pub fn mark_seen(turns: f64) -> f32 {
    ((0.25 - turns.abs()) / 0.13).clamp(0.0, 1.0) as f32
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::Shape;

    fn told(track: &mut Track, time: f64, at: [f64; 3]) {
        track.take(&Event::Scene(Scene { time, ..Scene::default() }, Some(at)), 10.0);
    }

    /// x = 25 t^2 (50 m/s2), told every 5 ms: at 12.5 ms it is 25 * 0.0125^2 = 3.90625 mm, where the straight line between
    /// 10 ms (2.5 mm) and 15 ms (5.625 mm) has 4.0625 mm, 0.156 mm too much. Across a gap of 60 ms nothing is said, nor
    /// before the first or past the last.
    #[test]
    fn the_tool_is_found_between_the_places_told() {
        let mut track = Track::default();
        let x = |t: f64| [25.0 * t * t, 0.0, 1.0];
        [0.0, 0.005, 0.01, 0.015, 0.02, 0.08].into_iter().for_each(|t| told(&mut track, t, x(t)));
        let at = track.tool_at(0.0125).unwrap();
        assert!((at[0] - 3.90625e-3).abs() < 1e-12 && (at[2] - 1.0).abs() < 1e-12, "{at:?}");
        assert_eq!(track.tool_at(0.08), Some(x(0.08)));
        assert_eq!([track.tool_at(0.05), track.tool_at(-0.01), track.tool_at(0.09)], [None; 3]);
        // The same moment told again (paused) is one place.
        told(&mut track, 0.08, [7.0, 0.0, 0.0]);
        assert_eq!(track.tool_at(0.08), Some([7.0, 0.0, 0.0]));
        // A sample tells it as well.
        track.take(&Event::Sample(vec![0.081], Some([8.0, 0.0, 0.0])), 10.0);
        assert_eq!(track.tool_at(0.081), Some([8.0, 0.0, 0.0]));
    }

    /// The machine takes the cycle at 100.000 s of its clock, the other at 3.004 s of its own: 96.996 s ahead. The machine
    /// needs 0.3 s to the first place and is at the second segment at 100.300 s, the other 0.5 s, at 3.504 s: from there on
    /// they do the same, 100.300 - 3.504 = 96.796 s apart.
    #[test]
    fn two_runs_are_matched_by_the_same_place_of_the_cycle() {
        let run = |events: &[Event]| {
            let mut track = Track::default();
            events.iter().for_each(|e| track.take(e, 10.0));
            track
        };
        let start = |t: f64| [Event::Taken(t), Event::Segment(Some(0), t + 0.001)];
        let (machine, other) = (run(&start(100.0)), run(&start(3.004)));
        let (ahead, best) = machine.ahead_of(&other, 97.0).unwrap();
        assert!((ahead - 96.996).abs() < 1e-9 && !best);
        // Commands taken at quite different times are not the same command.
        assert_eq!(machine.ahead_of(&other, 90.0), None);
        let second = |t: f64, at: f64| [&start(t)[..], &[Event::Segment(Some(1), at)]].concat();
        let (ahead, best) = run(&second(100.0, 100.3)).ahead_of(&run(&second(3.004, 3.504)), 97.0).unwrap();
        assert!((ahead - 96.796).abs() < 1e-9 && best);
    }

    fn scene(time: f64, x: f64) -> Scene {
        let part = Part::new("a", Shape::Box { size: [0.1; 3] }, [x, 0.0, 0.0], [0.5; 3]);
        Scene { time, parts: vec![part], tool: Some([x, 0.0, 0.0]), ..Scene::default() }
    }

    /// By hand: a part at 1 m/s recorded every 5 ms and replayed at a hundredth of the speed goes 0.1667 mm a frame, every
    /// frame, and not 5 mm every thirtieth.
    #[test]
    fn a_slow_replay_moves_in_every_frame() {
        let mut recorded = Scenes::new();
        (0..200).for_each(|k| record(&mut recorded, 0.005 * k as f64, &scene(0.005 * k as f64, 0.005 * k as f64), 5.0));
        let places: Vec<f64> =
            (0..600).map(|k| at(&recorded, 0.1 + k as f64 / 6000.0).unwrap().parts[0].pos[0]).collect();
        assert!(places.windows(2).all(|p| (p[1] - p[0] - 1.0 / 6000.0).abs() < 1e-9));
        // Beyond either end, the end.
        assert_eq!(at(&recorded, -1.0).unwrap().time, 0.0);
        assert_eq!(at(&recorded, 9.0).unwrap().parts[0].pos[0], 0.995);
    }

    /// Bounded, whatever comes: a thousand scenes over the window, evenly; fewer of a scene with very many parts; and a run
    /// that starts anew leaves nothing of the last.
    #[test]
    fn the_recording_is_bounded() {
        let mut recorded = Scenes::new();
        (0..20_000).for_each(|k| record(&mut recorded, 1e-3 * k as f64, &scene(1e-3 * k as f64, 0.0), 5.0));
        assert!((950..=RECORDED).contains(&recorded.len()), "{}", recorded.len());
        assert!(recorded.back().unwrap().0 - recorded.front().unwrap().0 > 4.9);
        let mut large = scene(0.0, 0.0);
        large.parts = vec![large.parts[0].clone(); RECORDED_PARTS / 100];
        let mut few = Scenes::new();
        (0..300).for_each(|k| record(&mut few, 0.05 * k as f64, &large, 5.0));
        assert!((90..=100).contains(&few.len()), "{}", few.len());
        record(&mut recorded, 0.0, &scene(0.0, 0.0), 5.0);
        assert_eq!(recorded.len(), 1);
    }

    /// Scenes that arrive in jerks (none for a frame, then two frames' worth) are drawn at an even pace: once under way no
    /// frame goes on by less than half or more than one and a half of the even step. Stopped, the view comes to the newest.
    #[test]
    fn the_live_view_goes_evenly_though_the_scenes_come_in_jerks() {
        for speed in [1.0, 0.1] {
            let (mut pace, frame) = (Pace::default(), 1.0 / 60.0);
            let newest = |k: usize| speed * frame * (k - k % 2) as f64;
            let drawn: Vec<f64> = (0..600).map(|k| pace.step(newest(k), frame, speed)).collect();
            for (k, w) in drawn.windows(2).enumerate().skip(180) {
                let step = (w[1] - w[0]) / (speed * frame);
                assert!((0.5..1.5).contains(&step), "at {speed}, frame {k}: {step}");
                assert!(w[1] <= newest(k + 1) && newest(k + 1) - w[1] < 4.0 * BEHIND * speed);
            }
            (0..60).for_each(|_| _ = pace.step(newest(599), frame, 0.0));
            assert_eq!(pace.step(newest(599), frame, 0.0), newest(599));
        }
        // A run that starts anew is drawn from its start.
        let mut pace = Pace { time: Some(9.0), newest: 9.0, rate: 1.0, ..Pace::default() };
        assert_eq!(pace.step(0.01, 0.016, 1.0), 0.01);
    }

    /// Slowed from full speed to a fiftieth, the scenes then 0.1 s of the screen's apart (every sixth frame: steps of 2 ms, or
    /// a busy computer): from half a second on every frame shows a later moment, never one that has not come.
    #[test]
    fn slowed_down_the_live_view_goes_on_in_every_frame() {
        let (mut pace, frame, speed) = (Pace::default(), 1.0 / 60.0, 0.02);
        (0..300).for_each(|k| _ = pace.step(frame * k as f64, frame, 1.0));
        let newest = |k: usize| frame * 299.0 + speed * frame * (k - k % 6) as f64;
        let drawn: Vec<f64> = (0..600).map(|k| pace.step(newest(k), frame, speed)).collect();
        for (k, w) in drawn.windows(2).enumerate().skip(30) {
            assert!(w[1] > w[0] && w[1] <= newest(k + 1), "frame {k}: {} to {} of {}", w[0], w[1], newest(k + 1));
        }
    }

    /// A mark is whole up to an eighth of a turn a picture and gone from a quarter on, either way round.
    #[test]
    fn a_fast_mark_fades_before_it_seems_to_turn_back() {
        assert_eq!([0.0, 0.1, -0.1, 0.25, -0.4, 3.0].map(mark_seen), [1.0, 1.0, 1.0, 0.0, 0.0, 0.0]);
    }
}
