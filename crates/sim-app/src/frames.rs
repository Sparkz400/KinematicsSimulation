//! How long the window's frames take, and what for: recorded all the time, shown by a switch of the view's controls and
//! written to the terminal by the screenshot hook (`SIM_APP_FRAMES`).

use crate::*;
use bevy::render::{Render, RenderApp, RenderSystems};
use std::collections::VecDeque;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
use std::time::Instant;

/// How many of the newest frames are kept: ten seconds at 60 a second.
pub const KEPT: usize = 600;

/// What a frame's time is split into, by the text key of each: from one frame's start to the next one's; the work on the
/// window's thread, and of that taking in what the simulation sent, the panels, and moving and drawing the scene; and
/// the renderer's thread, which works on the frame before meanwhile and waits there for the screen.
pub const PARTS: [&str; 7] = [
    "ui-frames-whole",
    "ui-frames-window",
    "ui-frames-news",
    "ui-frames-panels",
    "ui-frames-scene",
    "ui-frames-render",
    "ui-frames-input",
];

/// The shares of the frames that took no longer than the columns' values, and those columns' text keys.
pub const SHARES: [(f64, &str); 4] =
    [(0.5, "ui-frames-median"), (0.95, "ui-frames-95"), (0.99, "ui-frames-99"), (1.0, "ui-frames-worst")];

/// The newest frames' times per part (`PARTS`), ms.
#[derive(Resource, Default)]
pub struct FrameTimes {
    rows: VecDeque<[f64; PARTS.len()]>,
    now: [f64; PARTS.len()],
    started: Option<Instant>,
    mark: Option<Instant>,
    /// The renderer's last frame, in µs, written by its thread; it stays 0 without one.
    render: Arc<AtomicU64>,
}

/// Median and nearest-rank percentiles. Shared with the GPU benchmark.
pub fn frame_times(sorted: &[f64]) -> (f64, f64, f64) {
    let count = sorted.len();
    let median = (sorted[(count - 1) / 2] + sorted[count / 2]) / 2.;
    let percentile = |p: usize| sorted[(count * p).div_ceil(100) - 1];
    (median, percentile(95), percentile(99))
}

pub const BUDGET_MS: f64 = 1000. / 60.;

pub fn late_frames(ms: impl Iterator<Item = f64>) -> (usize, usize) {
    let (mut count, mut streak, mut worst) = (0, 0, 0);
    for t in ms {
        if t > BUDGET_MS {
            count += 1;
            streak += 1;
            worst = worst.max(streak);
        } else {
            streak = 0;
        }
    }
    (count, worst)
}

/// Ignore single stalls. There are at most two transitions until the run
/// pauses. In particular, never resize in response to a single slow redraw.
#[derive(Default)]
pub struct Adaptive {
    running: bool,
    consecutive: usize,
    recent: u32,
    hitches: u64,
    pub reduced: bool,
    settle: usize,
    pub scaled: bool,
    quiet: usize,
}

impl Adaptive {
    pub fn moving(&self) -> bool {
        self.quiet > 0
    }

    // Defer the full-size reflection and supersampling until the camera
    // settles. A busy renderer gets a bounded extra grace period.
    fn change(&mut self, changed: bool, ready: bool) {
        if changed {
            self.quiet = 12;
        } else if self.quiet > 0 {
            self.quiet = self.quiet.saturating_sub(if ready { 2 } else { 1 });
        }
    }

    fn observe_view(&mut self, enabled: bool, ms: f64, rect: [f32; 4], dpi: f32) {
        self.observe(enabled, ms);
        // Avoid allocating a supersampled playback target larger than
        // UHD only to discard it after a run of expensive frames. The
        // budget refers to the 3D view in physical pixels, excluding UI.
        if enabled && !self.reduced {
            let [left, top, right, bottom] = rect;
            let scale = dpi * stage::Quality::High.oversize();
            let size = Vec2::new(right - left, bottom - top) * scale;
            if size.x.round() * size.y.round() > 3840. * 2160. {
                self.reduce();
            }
        }
    }

    fn observe(&mut self, enabled: bool, ms: f64) {
        if !enabled {
            *self = Self::default();
        } else if !self.running {
            // The interval ending at the first running frame belongs to the
            // paused view (possibly a long export or a window resize).
            self.running = true;
        } else if self.settle > 0 {
            self.settle -= 1;
        } else if !self.scaled {
            self.consecutive = if ms > BUDGET_MS * 1.1 { self.consecutive + 1 } else { 0 };
            // Some views stay just below the first threshold with occasional fast
            // frames. Count 5 % overruns in a rolling 30-frame mask as well.
            self.recent = ((self.recent << 1) | u32::from(ms > 17.5)) & ((1 << 30) - 1);
            // The 4K run also showed frequent groups of only one to
            // three late frames. Count substantial misses across a second
            // at 60 Hz. Require one in each outer quarter of the window,
            // so that a single short burst cannot trigger a resize.
            self.hitches = ((self.hitches << 1) | u64::from(ms > 20.)) & ((1 << 60) - 1);
            let recurring =
                self.hitches.count_ones() >= 6 && self.hitches >> 45 != 0 && self.hitches & ((1 << 15) - 1) != 0;
            if self.consecutive >= 12 || self.recent.count_ones() >= 24 || recurring {
                // First drop the reflection and supersampling. Ignore the
                // next 30 frames (pipeline change). Only sustained overload
                // after that warrants a smaller target (64% of the pixels).
                self.reduce();
            }
        }
    }

    fn reduce(&mut self) {
        self.scaled = self.reduced;
        self.reduced = true;
        self.settle = 30;
        self.recent = 0;
        self.hitches = 0;
        self.consecutive = 0;
    }
}

/// Covers early returns from picking and dragging, including a missed pick.
pub struct Input<'a>(&'a mut f64, Instant);

impl Drop for Input<'_> {
    fn drop(&mut self) {
        *self.0 += self.1.elapsed().as_secs_f64() * 1e3;
    }
}

impl FrameTimes {
    pub fn input(&mut self) -> Input<'_> {
        Input(&mut self.now[6], Instant::now())
    }
    /// Forgets the frames so far.
    pub fn clear(&mut self) {
        self.rows.clear();
    }

    pub fn len(&self) -> usize {
        self.rows.len()
    }

    /// Per part the times of `SHARES`; `None` without a frame.
    pub fn table(&self) -> Option<[[f64; 4]; PARTS.len()]> {
        (!self.rows.is_empty()).then(|| {
            std::array::from_fn(|part| {
                let mut times: Vec<f64> = self.rows.iter().map(|row| row[part]).collect();
                times.sort_by(f64::total_cmp);
                let (median, p95, p99) = frame_times(&times);
                [median, p95, p99, times[times.len() - 1]]
            })
        })
    }

    fn since_mark(&mut self) -> f64 {
        self.mark.take().map_or(0.0, |at| at.elapsed().as_secs_f64() * 1e3)
    }
}

/// A frame begins: the one before is complete.
fn begin(
    mut times: ResMut<FrameTimes>,
    mut state: ResMut<State>,
    windows: Query<&Window, With<PrimaryWindow>>,
    mut last: Local<Option<(Orbit, [f32; 4], f32, bool)>>,
    programs: Option<Res<stage::Programs>>,
) {
    let times = &mut *times;
    let now = Instant::now();
    if let Some(started) = times.started.replace(now) {
        times.now[0] = now.duration_since(started).as_secs_f64() * 1e3;
        times.now[5] = times.render.load(Relaxed) as f64 / 1e3;
        let enabled = state.overlays.adaptive
            && state.overlays.quality == stage::Quality::High
            && state.posed.is_none()
            && !live::on(&state);
        let rect = state.view_rect;
        let dpi = windows.single().map_or(1., |window| window.scale_factor());
        let current = (state.orbit, rect, dpi, state.model.paused);
        let changed = last.replace(current) != Some(current) || state.seen != Some(state.orbit);
        state.adaptive.change(changed, programs.is_none_or(|p| p.ready()));
        let running = enabled && (!state.model.paused || state.adaptive.moving());
        state.adaptive.observe_view(running, times.now[0], rect, dpi);
        times.rows.push_back(times.now);
        let over = times.rows.len().saturating_sub(KEPT);
        times.rows.drain(..over);
    }
    times.now = [0.0; PARTS.len()];
}

fn mark(mut times: ResMut<FrameTimes>) {
    times.mark = Some(Instant::now());
}

/// The scene's systems are through: what the simulation sent was taken in among them.
fn scene_done(mut times: ResMut<FrameTimes>, state: Res<State>) {
    let news = state.model.polled.as_secs_f64() * 1e3;
    times.now[2] = news;
    times.now[4] = (times.since_mark() - news).max(0.0);
}

fn panels_done(mut times: ResMut<FrameTimes>) {
    times.now[3] = times.since_mark();
}

fn end(mut times: ResMut<FrameTimes>) {
    times.now[1] = times.started.map_or(0.0, |at| at.elapsed().as_secs_f64() * 1e3);
}

/// Has the frames recorded; `scene` and `panels` are the app's systems.
pub fn add(app: &mut App) {
    let times = FrameTimes::default();
    let render = times.render.clone();
    app.insert_resource(times)
        .add_systems(First, begin.before(bevy::time::TimeSystems))
        .add_systems(Update, (mark.before(SceneSystems), scene_done.after(SceneSystems)))
        .add_systems(EguiPrimaryContextPass, (mark.before(panels), panels_done.after(panels)))
        .add_systems(Last, end.after(save_settings));
    // Without a graphics card there is no renderer (the window tests).
    if let Some(app) = app.get_sub_app_mut(RenderApp) {
        let started = Arc::new(std::sync::Mutex::new(None::<Instant>));
        let begun = started.clone();
        app.add_systems(
            Render,
            (
                (move || drop(begun.lock().map(|mut at| *at = Some(Instant::now()))))
                    .before(RenderSystems::ExtractCommands),
                (move || {
                    let took = started.lock().ok().and_then(|at| Some(at.as_ref()?.elapsed().as_micros() as u64));
                    render.store(took.unwrap_or(0), Relaxed);
                })
                .after(RenderSystems::PostCleanup),
            ),
        );
    }
}

/// The table of the newest frames, over the view.
pub fn show(ui: &mut egui::Ui, times: &FrameTimes, tr: &dyn Fn(&str) -> String) {
    let Some(table) = times.table() else { return };
    egui::Grid::new("frame-times").striped(true).show(ui, |ui| {
        ui.label("");
        SHARES.iter().for_each(|(_, key)| drop(ui.weak(tr(key))));
        ui.end_row();
        for (key, row) in PARTS.iter().zip(table) {
            ui.label(tr(key)).on_hover_text(tr(&format!("{key}-hint")));
            row.iter().for_each(|ms| drop(ui.monospace(numbers::shown(&format!("{ms:.1}")))));
            ui.end_row();
        }
    });
    let (late, streak) = late_frames(times.rows.iter().map(|r| r[0]));
    ui.weak(format!("{} {late}/{} · {} {streak}", tr("ui-frames-late"), times.len(), tr("ui-frames-streak")));
}

/// The same table for the terminal.
pub fn text(times: &FrameTimes, title: &str, tr: &dyn Fn(&str) -> String) -> String {
    let mut out = format!("{title}\n{:40}", "");
    SHARES.iter().for_each(|(_, key)| out += &format!("{:>14}", tr(key)));
    for (key, row) in PARTS.iter().zip(times.table().unwrap_or_default()) {
        out += &format!("\n{:40}", tr(key));
        row.iter().for_each(|ms| out += &format!("{ms:14.2}"));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn moving_camera_keeps_the_native_target_until_settled() {
        for (ready, frames) in [(true, 6), (false, 12)] {
            let mut a = Adaptive::default();
            a.change(true, ready);
            for _ in 0..frames {
                assert!(a.moving());
                a.observe_view(true, 10., [0., 0., 3140., 1858.], 1.);
                assert!(a.reduced && !a.scaled);
                a.change(false, ready);
            }
            assert!(!a.moving());
            a.observe(false, 1.);
            assert!(!a.reduced);
        }
    }
    #[test]
    fn stalls_are_counted_in_time_order_and_quality_recovers_at_rest() {
        assert_eq!(late_frames([18., BUDGET_MS, 20., 22., 17., 10., 19.].into_iter()), (5, 3));
        let mut a = Adaptive::default();
        a.observe(true, 2000.); // A pause cannot use up one of the twelve frames.
        for _ in 0..11 {
            a.observe(true, 20.);
        }
        assert!(!a.reduced);
        a.observe(true, 20.);
        a.observe(true, 8.);
        assert!(a.reduced);
        a.observe(false, 20.);
        assert!(!a.reduced);
    }

    #[test]
    fn sustained_small_overruns_reduce_quality_but_vsync_jitter_does_not() {
        let mut a = Adaptive::default();
        for i in 0..600 {
            a.observe(true, if i % 2 == 0 { 17. } else { 18. });
        }
        assert!(!a.reduced);
        a.observe(false, 0.);
        a.observe(true, 2000.);
        for i in 0..30 {
            a.observe(true, if i % 5 == 0 { 16. } else { 18. });
            assert_eq!(a.reduced, i == 29);
        }
        a.observe(false, 20.);
        a.observe(true, 18.);
        assert!(!a.reduced);
    }

    #[test]
    fn repeated_hitches_in_two_windows_count_but_a_single_burst_does_not() {
        let mut a = Adaptive::default();
        a.observe(true, 2000.);
        for i in 0..120 {
            a.observe(true, if i < 10 { 22. } else { 10. });
        }
        assert!(!a.reduced);
        for scaled in [false, true] {
            for i in 1..=60 {
                a.observe(true, if i % 10 == 0 { 22. } else { 10. });
            }
            assert!(a.reduced);
            assert_eq!(a.scaled, scaled);
            for _ in 0..30 {
                a.observe(true, 10.);
            }
        }
        a.observe(false, 0.);
        for i in 0..180 {
            a.observe(true, if i % 30 == 0 { 30. } else { 10. });
        }
        assert!(!a.reduced);
    }

    #[test]
    fn large_views_start_at_native_resolution_when_adaptive_playback_is_enabled() {
        let mut a = Adaptive::default();
        // 2560×1440 at 1.5x exactly fills the 3840×2160 pixel budget.
        // On a 2x display even a 1570×929 panel would need 4710×2787.
        a.observe_view(true, 10., [20., 10., 2580., 1450.], 1.);
        assert!(!a.reduced);
        let panel = [50., 20., 1620., 949.];
        a.observe_view(true, 10., panel, 2.);
        assert!(a.reduced && !a.scaled);
        a.observe_view(false, 10., panel, 2.);
        assert!(!a.reduced && !a.scaled);
        a.observe_view(true, 10., panel, 2.);
        assert!(a.reduced && !a.scaled);
        for _ in 0..30 {
            a.observe_view(true, 45., panel, 2.);
        }
        assert!(!a.scaled);
    }

    #[test]
    fn scaling_only_after_a_second_sustained_overload() {
        let mut a = Adaptive::default();
        for _ in 0..(1 + 12 + 30 + 11) {
            a.observe(true, 23.0);
            assert!(!a.scaled);
        }
        assert!(a.reduced);
        a.observe(true, 23.);
        assert!(a.scaled);
        a.observe(false, 23.);
        assert!(!a.scaled && !a.reduced);
    }

    /// The middle pair is 50 and 51. The 95th and 99th samples are 95 and 99.
    #[test]
    fn the_shares_are_of_the_sorted_times() {
        let mut times = FrameTimes::default();
        assert!(times.table().is_none());
        times.rows.extend((1..=100).rev().map(|ms| [f64::from(ms); PARTS.len()]));
        assert_eq!(times.table().unwrap()[0], [50.5, 95.0, 99.0, 100.0]);
        times.clear();
        assert_eq!(times.len(), 0);
    }
}
