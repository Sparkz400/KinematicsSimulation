//! How long the window's frames take, and what for: recorded all the time, shown by a switch of the view's controls and
//! written to the terminal by the screenshot hook (`SIM_APP_FRAMES`).

use crate::*;
use bevy::app::{TaskPoolOptions, TaskPoolPlugin};
use bevy::diagnostic::{Diagnostic, DiagnosticsStore};
use bevy::render::render_resource::PollType;
use bevy::render::renderer::{RenderDevice, RenderQueue};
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

/// The most frames the card may have waiting. A slow one falls behind where nothing holds the renderer to the screen's
/// rate, and each frame's buffers are held until it is drawn: Windows' software renderer on two cores filled 37 GB with
/// the first sixty (27 December 2026).
const AHEAD: usize = 2;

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

/// A frame of the card's that is this long is about to be late, and one this short at the next larger size has room for it.
const BUSY_MS: f64 = 0.9 * BUDGET_MS;
const ROOM_MS: f64 = 0.75 * BUDGET_MS;
/// How much of the view's width and height one step takes away, and how many steps there are: down to 55 %, which at high
/// quality is 0.83 of the screen's own pixels.
const STEP: f32 = 0.05;
const STEPS: usize = 9;
/// Frames in a row that must be too long for a step down, and that must have room (one second) for a step up.
const DOWN: usize = 8;
const UP: usize = 60;

fn share(less: usize) -> f32 {
    1.0 - STEP * less as f32
}

/// How sharp the view is drawn while something moves, by how long the graphics card works on a frame. Nothing else follows
/// it: lamps, shadows, the mirror and the passes stay as the quality has them, since each of them seen to go or come is a
/// jump. And only the card's own time counts: where a frame waits for the processor fewer pixels do not help.
#[derive(Default)]
pub struct Adaptive {
    /// Steps taken away.
    less: usize,
    /// Frames in a row that were too long, or had room.
    over: usize,
    under: usize,
    /// Frames until the camera counts as standing.
    quiet: usize,
}

impl Adaptive {
    /// The share of the quality's own width and height that is drawn.
    pub fn share(&self) -> f32 {
        share(self.less)
    }

    pub fn moving(&self) -> bool {
        self.quiet > 0
    }

    fn change(&mut self, changed: bool) {
        self.quiet = if changed { 12 } else { self.quiet.saturating_sub(1) };
    }

    /// Takes in a frame: whether anything moves in it, and how long the card worked, where it tells. At rest the view goes
    /// back to its full sharpness, a step at a time as it left it.
    fn observe(&mut self, enabled: bool, running: bool, card: Option<f64>) {
        if !enabled {
            (self.less, self.over, self.under) = (0, 0, 0);
            return;
        }
        // The card's time goes with the pixels, with the square of the width.
        let room = |ms: f64| ms * f64::from(share(self.less.saturating_sub(1)) / share(self.less)).powi(2) < ROOM_MS;
        let over = running && card.is_some_and(|ms| ms > BUSY_MS);
        let under = self.less > 0 && (!running || card.is_some_and(room));
        self.over = if over { self.over + 1 } else { 0 };
        self.under = if under { self.under + 1 } else { 0 };
        if self.over >= DOWN && self.less < STEPS {
            (self.less, self.over) = (self.less + 1, 0);
        } else if self.under >= if running { UP } else { DOWN } {
            (self.less, self.under) = (self.less - 1, 0);
        }
    }
}

/// How long the card worked on the newest frame it has told of, in ms: its passes, those inside another one with that one.
/// `None` where it tells nothing (Metal) or nothing new.
fn card_ms(store: &DiagnosticsStore) -> Option<f64> {
    let passes = || {
        store.iter().filter(|d| {
            d.path().as_str().strip_suffix("/elapsed_gpu").is_some_and(|pass| pass.matches('/').count() == 1)
        })
    };
    let newest = passes().filter_map(|d| Some(d.measurement()?.time)).max()?;
    // A pass that ran for several cameras has as many times of the same moment.
    let of_it = |d: &Diagnostic| d.measurements().filter(|m| m.time == newest).map(|m| m.value).sum::<f64>();
    (newest.elapsed().as_millis() < 500).then(|| passes().map(of_it).sum())
}

/// Puts the window's thread and the renderer's a step before other programs' (`threads::go_first`). Not for the pictures
/// made on the side (`shoot`), which nobody waits for frame by frame.
pub fn go_first(app: &mut App) {
    sim_app::threads::go_first();
    if let Some(render) = app.get_sub_app_mut(RenderApp) {
        // One that has the world to itself runs on the thread that drives the renderer.
        render.add_systems(Render, |_: &mut World, mut done: Local<bool>| {
            if !std::mem::replace(&mut *done, true) {
                sim_app::threads::go_first();
            }
        });
    }
}

/// Bevy's workers, which every frame waits for, a step before other programs' too.
pub fn workers() -> TaskPoolPlugin {
    let mut options = TaskPoolOptions::default();
    options.compute.on_thread_spawn = Some(Arc::new(sim_app::threads::go_first));
    TaskPoolPlugin { task_pool_options: options }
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
    passes: Option<Res<DiagnosticsStore>>,
) {
    let times = &mut *times;
    let now = Instant::now();
    if let Some(started) = times.started.replace(now) {
        times.now[0] = now.duration_since(started).as_secs_f64() * 1e3;
        times.now[5] = times.render.load(Relaxed) as f64 / 1e3;
        let enabled = state.overlays.adaptive
            && state.overlays.quality == stage::Quality::High
            && state.posed.is_none()
            && !(state.overlays.steady && state.overlays.can_steady())
            && !live::on(&state);
        let rect = state.view_rect;
        let dpi = windows.single().map_or(1., |window| window.scale_factor());
        let current = (state.orbit, rect, dpi, state.model.paused);
        let changed = last.replace(current) != Some(current) || state.seen != Some(state.orbit);
        state.adaptive.change(changed);
        let running = !state.model.paused || state.adaptive.moving();
        state.adaptive.observe(enabled, running, passes.and_then(|p| card_ms(&p)));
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
        let mut sent = VecDeque::new();
        let keep_pace = move |queue: Res<RenderQueue>, card: Res<RenderDevice>| {
            sent.push_back(queue.submit([]));
            if sent.len() > AHEAD {
                // A card that is lost is told by the renderer.
                let _ = card.poll(PollType::Wait { submission_index: sent.pop_front(), timeout: None });
            }
        };
        app.add_systems(Render, keep_pace.after(RenderSystems::Render).before(RenderSystems::Cleanup));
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
    use bevy::diagnostic::DiagnosticMeasurement;

    #[test]
    fn late_frames_are_counted_in_time_order() {
        assert_eq!(late_frames([18., BUDGET_MS, 20., 22., 17., 10., 19.].into_iter()), (5, 3));
    }

    /// By hand: a card that needs 24 ms for the whole view needs 24 s^2 for a share s of its width. Above 15 ms (0.9 of 1/60
    /// s) it steps down: at 0.80 it takes 15.36, at 0.75 13.5, which is where it stays, since the step back up would take
    /// 15.36 and there is room below 12.5 only. Five steps of eight frames each.
    #[test]
    fn the_view_gets_as_much_smaller_as_the_card_needs() {
        let mut a = Adaptive::default();
        let mut frames = 0;
        while a.less < 5 {
            let before = a.less;
            a.observe(true, true, Some(24.0 * f64::from(a.share()).powi(2)));
            assert!(a.less <= before + 1, "a step at a time");
            frames += 1;
            assert!(frames < 100);
        }
        assert_eq!(frames, 5 * DOWN);
        for _ in 0..1000 {
            a.observe(true, true, Some(24.0 * f64::from(a.share()).powi(2)));
            assert!((a.share() - 0.75).abs() < 1e-6);
        }
        // At rest it is drawn in full again, a step at a time as well.
        (0..5 * DOWN).for_each(|_| a.observe(true, false, Some(24.0)));
        assert_eq!(a.share(), 1.0);
    }

    /// Late frames of a processor that is busy elsewhere take no sharpness: the card worked 3 ms on each. Nor does a card
    /// that does not tell, nor single long frames.
    #[test]
    fn only_the_cards_own_time_takes_sharpness() {
        let mut a = Adaptive::default();
        for i in 0..600 {
            a.observe(true, true, [Some(3.0), None, Some(40.0)][i % 3]);
            assert_eq!(a.share(), 1.0);
        }
        (0..600).for_each(|_| a.observe(true, true, None));
        assert_eq!(a.share(), 1.0);
        // Never below the least, and in full at once where the mode is switched off.
        (0..1000).for_each(|_| a.observe(true, true, Some(90.0)));
        assert!((a.share() - 0.55).abs() < 1e-6);
        a.observe(false, true, Some(90.0));
        assert_eq!(a.share(), 1.0);
    }

    /// By hand: two cameras' passes of 2 and 3 ms and one of 1 ms, all of the newest frame, make 6; the pass inside another
    /// (its path one longer), the processor's times and the frame before do not count.
    #[test]
    fn the_cards_time_is_the_sum_of_a_frames_passes() {
        let mut store = DiagnosticsStore::default();
        assert_eq!(card_ms(&store), None);
        let now = Instant::now();
        let before = now - std::time::Duration::from_millis(16);
        for (path, ms, time) in [
            ("render/opaque/elapsed_gpu", 7.0, before),
            ("render/opaque/elapsed_gpu", 2.0, now),
            ("render/opaque/elapsed_gpu", 3.0, now),
            ("render/smaa/elapsed_gpu", 1.0, now),
            ("render/smaa/edges/elapsed_gpu", 0.5, now),
            ("render/smaa/elapsed_cpu", 9.0, now),
        ] {
            let path = bevy::diagnostic::DiagnosticPath::new(path);
            if store.get(&path).is_none() {
                store.add(Diagnostic::new(path.clone()));
            }
            store.get_mut(&path).unwrap().add_measurement(DiagnosticMeasurement { time, value: ms });
        }
        assert_eq!(card_ms(&store), Some(6.0));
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
