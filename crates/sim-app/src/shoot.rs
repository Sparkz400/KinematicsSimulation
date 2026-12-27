//! Pictures and films of the 3D view, larger and smoother than the window shows it: made by a second app of the same parts,
//! light and marks, without a window and on a thread of its own, while the window goes on. Every picture is the mean of many,
//! each of a moment of its own within the time the shutter is open, seen past a pixel's edge by a share of it and lit from
//! another spot of the lamp: that is the motion blur, the smooth edges and the soft shadows. A film's moments are the
//! simulation's own (`Session::driven`), however long a picture takes.

use crate::*;
use bevy::app::TerminalCtrlCHandlerPlugin;
use bevy::camera::{CameraOutputMode, ImageRenderTarget};
use bevy::ecs::schedule::ScheduleLabel;
use bevy::light::{EnvironmentMapLight, Skybox};
use bevy::log::LogPlugin;
use bevy::render::RenderPlugin;
use bevy::render::camera::TemporalJitter;
use bevy::render::gpu_readback::{Readback, ReadbackComplete};
use bevy::render::pipelined_rendering::PipelinedRenderingPlugin;
use bevy::render::render_resource::{BlendState, PollType, TextureUsages};
use bevy::render::renderer::RenderDevice;
use bevy::render::settings::WgpuSettings;
use bevy::window::WindowResolution;
use bevy::winit::WinitPlugin;
use bevy_egui::{EguiContext, EguiSchedule};
use sim_app::film::{self, Exposure, Reel, Timing};
use sim_app::model::Sitting;
use sim_app::session::Driver;
use sim_app::tracer;
use sim_components::analysis::Progress;
use std::path::PathBuf;
use std::sync::atomic::Ordering::Relaxed;
use std::sync::{Arc, Mutex};

/// What the view of the second app is to draw, told picture by picture.
#[derive(Default)]
pub struct Posed {
    pub scene: Scene,
    pub ghost: Option<Scene>,
    /// How far the two tools are apart, m (`Ghost::apart`).
    pub apart: Option<f64>,
    /// What the labels say, which stay legible while the parts blur.
    pub said: Option<Scene>,
    /// Which of how many pictures averaged into one this is.
    pub sample: usize,
    pub of: usize,
    pub marks: bool,
    /// Nothing behind the machine: no floor, no room.
    pub clear: bool,
    /// Sharp only where the camera turns round, as through a lens (`stage::focus`).
    pub lens: bool,
}

/// What the window shows, for a picture of the same.
pub struct Look {
    sitting: Sitting,
    overlays: ui::Overlays,
    panels: ui::PanelState,
    shown: shown::Shown,
    measure: Option<measure::Measure>,
    /// From where; `None` frames the whole machine as seen from `turned`.
    orbit: Option<Orbit>,
    turned: (f32, f32),
    /// The view's width for its height, which a narrower picture stands further back for.
    aspect: f32,
    /// What it draws now, with the compared run, the machine's last seconds and the path it has travelled.
    scene: Option<Scene>,
    ghost: Option<(String, Config, Scene, Option<f64>)>,
    time: Option<f64>,
    recorded: Scenes,
    trail: Vec<TrailPoint>,
}

impl Look {
    pub fn of(state: &State) -> Self {
        let [left, top, right, bottom] = state.view_rect;
        let ghost = state.ghost.as_ref();
        Self {
            sitting: state.model.sitting(),
            overlays: state.overlays,
            panels: state.panels,
            shown: state.shown.clone(),
            measure: state.measure.clone(),
            orbit: Some(state.seen.unwrap_or(state.orbit)),
            turned: (state.orbit.yaw, state.orbit.pitch),
            aspect: (right - left).max(1.0) / (bottom - top).max(1.0),
            scene: Some(state.drawn.clone()),
            ghost: ghost.map(|g| {
                let apart = g.apart(&state.model.track, state.timeline, state.now);
                (g.label.clone(), g.config.clone(), g.shown(state.timeline, state.now), apart)
            }),
            time: state.timeline.time,
            recorded: state.recorded.clone(),
            trail: state.trail_points.clone(),
        }
    }

    /// The whole machine from a side, `at` seconds into its cycle: without a window that shows it.
    pub fn plain(model: &Model, turned: (f32, f32), quality: Quality) -> Self {
        Self {
            sitting: model.sitting(),
            overlays: ui::Overlays { quality, ..default() },
            panels: ui::PanelState::default(),
            shown: Default::default(),
            measure: None,
            orbit: None,
            turned,
            aspect: 1.0,
            scene: None,
            ghost: None,
            time: None,
            recorded: Scenes::new(),
            trail: Vec::new(),
        }
    }
}

/// A picture or a film asked for.
pub struct Order {
    pub look: Look,
    /// Its width and height in pixels; a film's are even.
    pub size: [u32; 2],
    pub marks: bool,
    pub clear: bool,
    /// A still picture has a depth of field.
    pub lens: bool,
    pub path: PathBuf,
    pub what: What,
}

pub enum What {
    /// The moment the look has, else this many seconds into the motion; as the mean of so many pictures.
    Still {
        at: f64,
        samples: usize,
    },
    /// The same moment ray-traced on the processor, with so many paths for each pixel; without marks.
    Traced {
        at: f64,
        paths: u32,
    },
    Film {
        timing: Timing,
        ffmpeg: Option<PathBuf>,
    },
}

/// What the dialog makes (`ui::export`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Picture,
    Traced,
    Film,
}

/// The kind of a film's file; `Png` is a folder of numbered pictures.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ending {
    Mp4,
    Webm,
    Png,
}

impl Ending {
    pub fn id(self) -> &'static str {
        match self {
            Self::Mp4 => "mp4",
            Self::Webm => "webm",
            Self::Png => "png",
        }
    }
}

/// What the dialog is asked with; kept while the app runs.
#[derive(Clone, Debug, PartialEq)]
pub struct Form {
    pub kind: Kind,
    pub size: [u32; 2],
    pub marks: bool,
    pub clear: bool,
    /// A picture has a depth of field.
    pub lens: bool,
    /// Of a ray-traced picture: paths for each pixel.
    pub paths: u32,
    pub timing: Timing,
    pub ending: Ending,
}

impl Default for Form {
    fn default() -> Self {
        Self {
            kind: Kind::Picture,
            size: [3840, 2160],
            marks: true,
            clear: false,
            lens: false,
            paths: 512,
            timing: Timing { start: 0.0, length: 5.0, speed: 1.0, fps: 60, samples: 16, open: 0.5 },
            ending: Ending::Mp4,
        }
    }
}

impl Form {
    /// The ending of the file it makes.
    pub fn file(&self) -> &'static str {
        if self.kind == Kind::Film { self.ending.id() } else { "png" }
    }

    /// The work it asks for. `at`: the moment of a picture of a look without one, s.
    pub fn order(&self, look: Look, at: f64, path: PathBuf, ffmpeg: Option<PathBuf>) -> Order {
        // Another ending would make another kind of file.
        let named = path.extension().is_some_and(|e| e.eq_ignore_ascii_case(self.file()));
        let path = if named { path } else { PathBuf::from(format!("{}.{}", path.display(), self.file())) };
        let (what, clear, size) = match self.kind {
            Kind::Picture => (What::Still { at, samples: STILL_SAMPLES }, self.clear, self.size),
            Kind::Traced => (What::Traced { at, paths: self.paths }, self.clear, self.size),
            // The usual codecs store colour at half the size, and no transparency.
            Kind::Film => (
                What::Film { timing: self.timing, ffmpeg },
                self.clear && self.ending == Ending::Png,
                self.size.map(|s| s & !1),
            ),
        };
        Order { look, size, marks: self.marks, clear, lens: self.lens && self.kind != Kind::Film, path, what }
    }
}

/// The dialog's form and the picture or film on its way.
#[derive(Default)]
pub struct Shooting {
    pub form: Form,
    /// The ffmpeg the user has chosen, for the settings, and the one there is.
    pub chosen: Option<String>,
    pub ffmpeg: Option<PathBuf>,
    job: Option<Job<Vec<Message>>>,
}

impl Shooting {
    /// The dialog is opened: a film shows the whole motion, `whole` long, unless it was asked for otherwise.
    pub fn open(&mut self, whole: Option<f64>) {
        self.look();
        if let Some(whole) = whole.filter(|_| self.form.timing == Form::default().timing) {
            self.form.timing.length = whole;
        }
    }

    /// Looks for ffmpeg, which may have been installed since.
    pub fn look(&mut self) {
        self.ffmpeg = film::find_ffmpeg(self.chosen.as_deref());
    }

    pub fn start(&mut self, order: Order) {
        self.job = Some(Job::spawn(move |progress| make(order, progress)));
    }

    /// Pictures or rows of them done, of how many; 0 of 0 until it can begin.
    pub fn progress(&self) -> Option<(usize, usize)> {
        let progress = &self.job.as_ref()?.progress;
        Some((progress.done.load(Relaxed), progress.total.load(Relaxed)))
    }

    pub fn stop(&self) {
        if let Some(job) = &self.job {
            job.progress.cancel.store(true, Relaxed);
        }
    }

    pub fn stopping(&self) -> bool {
        self.job.as_ref().is_some_and(|job| job.progress.cancel.load(Relaxed))
    }

    /// What it has to say once it has ended; waited for no longer than `patience`. A stopped one has taken away what it had
    /// written by then.
    pub fn poll(&mut self, patience: std::time::Duration) -> Vec<Message> {
        let Some(ended) = self.job.as_ref().and_then(|job| job.wait(patience)) else { return Vec::new() };
        let stopped = self.stopping();
        self.job = None;
        match ended {
            Ok(said) => said,
            Err(_) if stopped => vec![("ui-shoot-stopped", String::new())],
            Err(why) => vec![why],
        }
    }
}

/// The largest side a picture can have: what every graphics card can draw at once.
pub const LARGEST: u32 = 8192;

/// Pictures averaged into a still one: past these no edge or shadow gets smoother to the eye.
pub const STILL_SAMPLES: usize = 64;

/// So long the second app may take until it can draw (CAD files to read, the graphics card's programs to compile), s.
const PATIENCE: std::time::Duration = std::time::Duration::from_secs(180);

/// Makes what was asked for and says where it is. For a thread of its own; `progress` counts it and can stop it.
pub fn make(order: Order, progress: &Progress) -> Result<Vec<Message>, Message> {
    let Order { look, size, marks, clear, lens, path, what } = order;
    let failed = |why: String| ("ui-film-failed", why);
    if size.iter().any(|s| !(16..=LARGEST).contains(s)) {
        return Err(("ui-shoot-size", format!("{} x {}", size[0], size[1])));
    }
    if let What::Film { timing: t, .. } = &what
        && !(t.start >= 0.0 && t.length > 0.0 && t.speed > 0.0 && t.fps > 0 && t.samples > 0)
    {
        return Err(("ui-shoot-timing", format!("{} s, {} s, {}, {}/s", t.start, t.length, t.speed, t.fps)));
    }
    let traced = matches!(what, What::Traced { .. });
    let mut studio = Studio::new(look, size, marks && !traced, clear, !traced)?;
    // The marks in space blur with what they stand on, the labels stay (`letter`).
    studio.state().posed.as_mut().unwrap().lens = lens && !traced;
    match what {
        What::Still { at, samples } => {
            studio.come_to(at, progress)?;
            studio.ready(progress)?;
            progress.total.store(samples, Relaxed);
            let mut exposure = Exposure::new(size);
            let mut picture = None;
            let mut take = |pixels| {
                if let Some(frame) = exposure.capture(pixels, samples, clear) {
                    picture = Some(frame);
                }
            };
            for sample in 0..samples {
                studio.pose(sample, samples);
                studio.draw(progress, &mut take)?;
                progress.done.fetch_add(1, Relaxed);
            }
            studio.finish(samples, progress, &mut take)?;
            film::save_png(&path, size, picture.ok_or_else(|| failed(path.display().to_string()))?)
                .map_err(|why| failed(format!("{}: {why}", path.display())))?;
            Ok(vec![("ui-shoot-saved", path.display().to_string())])
        }
        What::Traced { at, paths } => {
            studio.come_to(at, progress)?;
            studio.pose(0, 1);
            studio.ready(progress)?;
            let scene = traced::gather(studio.app.world_mut());
            let state = studio.state();
            let focus = state.seen.unwrap_or(state.orbit).distance;
            let said = studio.said();
            // Its memory is wanted for the picture.
            drop(studio);
            let (scene, eye, tones) = scene.ok_or(("ui-shoot-not-ready", String::new()))?;
            let eye = tracer::Eye { lens: lens.then_some(focus), ..eye };
            let light = tracer::trace(&scene, &eye, size, paths, progress)?;
            film::save_png(&path, size, tracer::develop(&light, size[0] as usize, &tones))
                .map_err(|why| failed(format!("{}: {why}", path.display())))?;
            Ok([("ui-shoot-saved", path.display().to_string())].into_iter().chain(said).collect())
        }
        What::Film { timing, ffmpeg } => {
            studio.perform(timing.start, progress)?;
            studio.ready(progress)?;
            let reel = Reel::new(&path, size, timing.fps, ffmpeg.as_deref())?;
            let made = film::shoot(reel, &timing, clear, progress, |moment, take| match moment {
                Some((frame, sample)) => {
                    let time = timing.time(frame, sample);
                    studio.turn(frame, sample, &timing);
                    studio.go_to(time, sample == 0);
                    studio.pose(sample, timing.samples);
                    studio.draw(progress, take)
                }
                None => studio.finish(timing.frames() * timing.samples, progress, take),
            })?;
            let mut said = vec![("ui-shoot-saved", made.display().to_string())];
            said.extend(studio.said());
            Ok(said)
        }
    }
}

#[derive(ScheduleLabel, Clone, Debug, PartialEq, Eq, Hash)]
struct LetterPass;

/// The camera whose egui writes the labels over the picture.
#[derive(Component)]
struct Letters;

/// What came back from the graphics card, in the order it was drawn.
#[derive(Resource, Clone, Default)]
struct Arrived(Arc<Mutex<Vec<Vec<u8>>>>);

/// The second app and what goes on in it.
struct Studio {
    app: App,
    driver: Driver,
    ghost: Option<Driver>,
    /// Put in place once the machine stands in the app, which frames it its own way first.
    look: Option<Aim>,
    scene: Option<Scene>,
    /// How many pictures have come of those drawn for the exposure.
    taken: usize,
    /// The camera's turn at the film's start, where it goes round the machine.
    from: f32,
    /// The graphics card draws; without it the app only puts everything in its place.
    draws: bool,
}

struct Aim {
    overlays: ui::Overlays,
    shown: shown::Shown,
    measure: Option<measure::Measure>,
    orbit: Option<Orbit>,
    turned: (f32, f32),
}

impl Studio {
    fn new(look: Look, size: [u32; 2], marks: bool, clear: bool, draws: bool) -> Result<Self, Message> {
        let wrong = |e: sim_core::ConfigError| (e.key(), e.detail().to_string());
        let (model, driver) = Model::of_sitting(look.sitting)?;
        let version = model.config.version();
        let overlays = ui::Overlays { tool_view: false, mode: false, frames: false, ..look.overlays };
        let overlays = if marks { overlays } else { overlays.unmarked() };
        // Letters and lines as large as in a window of this height.
        let scale = size[1] as f32 / 1080.0;
        let [width, height] = size.map(|s| s as f32 / scale);
        let resolution = WindowResolution::new(size[0], size[1]).with_scale_factor_override(scale);
        let card = if draws { stage::card() } else { WgpuSettings { backends: None, ..default() } };
        let mut app = App::new();
        app.add_plugins(
            DefaultPlugins
                .build()
                // One app only can have the log and the terminal; pictures are drawn one after the other.
                .disable::<LogPlugin>()
                .disable::<TerminalCtrlCHandlerPlugin>()
                .disable::<WinitPlugin>()
                .disable::<PipelinedRenderingPlugin>()
                .set(RenderPlugin { synchronous_pipeline_compilation: true, render_creation: card.into(), ..default() })
                .set(WindowPlugin {
                    primary_window: Some(Window { resolution, ..default() }),
                    close_when_requested: false,
                    ..default()
                }),
        );
        add_app(&mut app, model);
        let arrived = Arrived::default();
        app.insert_resource(arrived)
            .add_systems(Update, (stage::sway, strip).chain().after(SceneSystems))
            .add_systems(LetterPass, letter)
            .edit_schedule(LetterPass, single_threaded);
        app.finish();
        app.cleanup();
        let mut ghost_driver = None;
        let mut state = app.world_mut().resource_mut::<State>();
        state.view_rect = [0.0, 0.0, width, height];
        (state.panels, state.overlays, state.quality_picked) = (look.panels, overlays, true);
        // Not the panels' own business: nothing is open or picked but the part.
        (state.panels.over, state.panels.place) = (None, false);
        (state.recorded, state.trail_points, state.timeline.time) = (look.recorded, look.trail, look.time);
        state.posed = Some(Posed { marks, clear, ..default() });
        if let Some((label, config, scene, apart)) = look.ghost {
            let (session, driver) = Session::driven(state.model.entry, &config).map_err(wrong)?;
            ghost_driver = Some(driver);
            state.ghost = Some(Ghost { scene: scene.clone(), ..Ghost::new(session, label, version, config) });
            state.posed.as_mut().unwrap().apart = apart;
            state.posed.as_mut().unwrap().ghost = Some(scene);
        }
        // A narrower picture than the view has the same width of it.
        let further = (look.aspect * height / width).max(1.0);
        let orbit = look.orbit.map(|orbit| Orbit { distance: orbit.distance * further, ..orbit });
        let from = orbit.map_or(look.turned.0, |orbit| orbit.yaw);
        let aim = Aim { overlays, shown: look.shown, measure: look.measure, orbit, turned: look.turned };
        Ok(Self { app, driver, ghost: ghost_driver, look: Some(aim), scene: look.scene, taken: 0, from, draws })
    }

    fn state(&mut self) -> Mut<'_, State> {
        self.app.world_mut().resource_mut::<State>()
    }

    /// A still picture's moment: the look's, else `at` seconds into the motion.
    fn come_to(&mut self, at: f64, progress: &Progress) -> Result<(), Message> {
        match self.scene.take() {
            Some(scene) => {
                self.state().posed.as_mut().unwrap().scene = scene;
                Ok(())
            }
            None => self.perform(at, progress),
        }
    }

    /// Sets the machine going from its start, and as far as `until`.
    fn perform(&mut self, until: f64, progress: &Progress) -> Result<(), Message> {
        let mut state = self.state();
        let state = &mut *state;
        (state.timeline.time, state.recorded) = (None, Scenes::new());
        state.trail_points.clear();
        state.model.perform();
        if let Some(ghost) = &mut state.ghost {
            let command = state.model.path_run.as_ref().map(|run| Command::Trajectory(run.points.clone()));
            ghost.command(command.unwrap_or(Command::StartCycle));
        }
        let mut time = 0.0;
        self.go_to(0.0, true);
        // What it refuses is told by now; a film of a machine that stands is none.
        self.state().model.poll();
        if let Some(refused) = self.said().pop() {
            return Err(refused);
        }
        while time < until {
            stop_asked(progress)?;
            time = f64::min(time + 0.02, until);
            self.go_to(time, true);
        }
        Ok(())
    }

    /// The moment to draw next. The labels say what it is where a picture of the film starts (`first`).
    fn go_to(&mut self, time: f64, first: bool) {
        let mut state = self.app.world_mut().resource_mut::<State>();
        let state = &mut *state;
        let scene = if let (true, Some(line)) = (state.model.views.line_shown, &mut state.model.views.recorded) {
            (line.time, line.playing) = (time.min(line.length()), false);
            line.scene()
        } else {
            self.driver.scene_at(time, state.model.exaggeration)
        };
        replay::record(&mut state.recorded, time, &scene, state.model.window_s);
        let ghost = self.ghost.as_mut().map(|driver| driver.scene_at(time, state.model.exaggeration));
        let tools = self.driver.tool().zip(self.ghost.as_ref().and_then(Driver::tool));
        let posed = state.posed.as_mut().unwrap();
        if first {
            posed.apart = tools.map(|(a, b)| ghost::distance(a, b));
            posed.said = Some(scene.clone());
        }
        (posed.scene, posed.ghost) = (scene, ghost);
    }

    /// The camera goes round the machine as the presentation does.
    fn turn(&mut self, frame: usize, sample: usize, timing: &Timing) {
        let from = self.from;
        let mut state = self.state();
        if state.overlays.turntable {
            let seconds = (timing.time(frame, sample) - timing.start) / timing.speed;
            state.orbit.yaw = from + orbit::TURNTABLE * seconds as f32;
        }
    }

    fn pose(&mut self, sample: usize, of: usize) {
        let mut state = self.state();
        let posed = state.posed.as_mut().unwrap();
        (posed.sample, posed.of) = (sample, of);
    }

    /// Draws until all is there that the picture needs, and the camera stands where it is to.
    fn ready(&mut self, progress: &Progress) -> Result<(), Message> {
        let start = std::time::Instant::now();
        let mut still = 0;
        while still < 8 {
            stop_asked(progress)?;
            if start.elapsed() > PATIENCE {
                return Err(("ui-shoot-not-ready", String::new()));
            }
            self.update();
            let world = self.app.world_mut();
            let waits = world.query_filtered::<(), With<GeneratedEnvironmentMapLight>>().iter(world).count() > 0
                || world.query_filtered::<(), (With<WorldCamera>, With<EnvironmentMapLight>)>().iter(world).count()
                    == 0;
            let waits = waits && self.draws;
            let state = self.state();
            let framed = !state.fit;
            if state.bounds.is_none() || waits || state.cad_files.reading() || state.model.working() {
                continue;
            }
            if let Some(aim) = self.look.take() {
                let mut state = self.state();
                (state.overlays, state.shown, state.measure) = (aim.overlays, aim.shown, aim.measure);
                match aim.orbit {
                    Some(orbit) => (state.orbit, state.fit, state.moved) = (orbit, false, true),
                    None => (state.orbit.yaw, state.orbit.pitch, state.fit) = (aim.turned.0, aim.turned.1, true),
                }
            } else if !framed {
                continue;
            }
            still += 1;
        }
        if self.draws {
            self.expose();
        }
        Ok(())
    }

    /// From now on every picture drawn is read back.
    fn expose(&mut self) {
        let world = self.app.world_mut();
        let picture = picture_of(world).handle;
        if let Some(mut image) = world.resource_mut::<Assets<Image>>().get_mut(&picture) {
            image.texture_descriptor.usage |= TextureUsages::COPY_SRC;
        }
        self.update();
        let world = self.app.world_mut();
        world.spawn(Readback::texture(picture)).observe(|back: On<ReadbackComplete>, arrived: Res<Arrived>| {
            if let Ok(mut arrived) = arrived.0.lock() {
                arrived.push(back.event().data.clone());
            }
        });
    }

    fn update(&mut self) {
        self.app.update();
        // Until the graphics card is done: else pictures would pile up in its memory.
        if let Some(device) =
            self.app.get_sub_app(bevy::render::RenderApp).and_then(|r| r.world().get_resource::<RenderDevice>())
        {
            let _ = device.poll(PollType::wait_indefinitely());
        }
    }

    /// Draws the picture posed, and hands on those that have come.
    fn draw(&mut self, progress: &Progress, take: &mut dyn FnMut(Vec<u8>)) -> Result<(), Message> {
        stop_asked(progress)?;
        self.update();
        let arrived = self.app.world().resource::<Arrived>().0.clone();
        let came = arrived.lock().map(|mut arrived| std::mem::take(&mut *arrived)).unwrap_or_default();
        for pixels in came {
            self.taken += 1;
            take(pixels);
        }
        Ok(())
    }

    /// Hands on the last pictures of `all`, which come after they are drawn.
    fn finish(&mut self, all: usize, progress: &Progress, take: &mut dyn FnMut(Vec<u8>)) -> Result<(), Message> {
        let start = std::time::Instant::now();
        while self.taken < all {
            if start.elapsed() > PATIENCE {
                return Err(("ui-shoot-not-ready", String::new()));
            }
            let left = all - self.taken;
            let mut handed = 0;
            self.draw(progress, &mut |pixels| {
                handed += 1;
                // One more than were asked for may come: the last drawn while waiting.
                if handed <= left {
                    take(pixels);
                }
            })?;
        }
        Ok(())
    }

    /// What the run said meanwhile (a drive tripped), except what the window has said already.
    fn said(&mut self) -> Vec<Message> {
        let mut said = std::mem::take(&mut self.state().model.messages);
        said.retain(|(key, _)| !key.starts_with("limit-"));
        said
    }
}

fn stop_asked(progress: &Progress) -> Result<(), Message> {
    if progress.cancel.load(Relaxed) { Err(("ui-job-cancelled", String::new())) } else { Ok(()) }
}

fn picture_of(world: &mut World) -> ImageRenderTarget {
    let target = world.query_filtered::<&RenderTarget, With<WorldCamera>>().single(world);
    match target {
        Ok(RenderTarget::Image(picture)) => picture.clone(),
        _ => unreachable!("the view is drawn into a picture"),
    }
}

/// Where in the pixel picture `k` of many looks, from its middle, a share of its width: evenly spread however many are
/// taken (the R2 sequence).
fn within_pixel(k: usize) -> Vec2 {
    let at = |step: f64| ((0.5 + step * k as f64).fract() - 0.5) as f32;
    vec2(at(0.754_877_666_246_693), at(0.569_840_290_998_053))
}

/// After the view's own systems have set the camera and the marks up as in a window: the look a share of a pixel aside for
/// this picture, no smoothing of edges, which that does better, and without the background or the marks where none are
/// wanted.
#[allow(clippy::type_complexity)]
fn strip(
    state: Res<State>,
    mut commands: Commands,
    camera: Single<(Entity, &mut Transform, &mut Camera, &RenderTarget, Has<Letters>), With<WorldCamera>>,
    letters: Query<(), With<Letters>>,
    mut lines: ResMut<GizmoConfigStore>,
    mut hidden: Query<&mut Visibility>,
) {
    let Some(posed) = &state.posed else { return };
    let (entity, mut place, mut camera, target, _) = camera.into_inner();
    let aside = within_pixel(posed.sample);
    let mut world = commands.entity(entity);
    world.remove::<(bevy::anti_alias::smaa::Smaa, bevy::anti_alias::fxaa::Fxaa)>();
    if state.overlays.ortho {
        // Without perspective the jitter's own way of doing it leans the picture instead.
        let distance = state.seen.as_ref().unwrap_or(&state.orbit).distance;
        let pixel = 2.0 * distance * std::f32::consts::FRAC_PI_8.tan() / picture_height(target);
        let shift = place.rotation * (aside * pixel).extend(0.0);
        place.translation += shift;
    } else {
        world.insert(TemporalJitter { offset: aside });
    }
    if posed.clear {
        world.remove::<(Skybox, Bloom)>();
        camera.clear_color = ClearColorConfig::Custom(Color::NONE);
        if let Some(mut floor) = state.floor.and_then(|(floor, ..)| hidden.get_mut(floor).ok()) {
            *floor = Visibility::Hidden;
        }
    }
    if !posed.marks {
        lines.iter_mut().for_each(|(_, config, _)| config.enabled = false);
    } else if letters.is_empty()
        && let RenderTarget::Image(picture) = target
    {
        commands.spawn((
            Letters,
            Camera2d,
            Camera {
                order: 1,
                clear_color: ClearColorConfig::Custom(Color::NONE),
                output_mode: CameraOutputMode::Write {
                    blend_state: Some(BlendState::PREMULTIPLIED_ALPHA_BLENDING),
                    clear_color: ClearColorConfig::None,
                },
                ..default()
            },
            RenderLayers::none(),
            Msaa::Off,
            RenderTarget::Image(picture.clone()),
            EguiSchedule::new(LetterPass),
        ));
    }
}

fn picture_height(target: &RenderTarget) -> f32 {
    // The studio's window is 1080 of the letters' pixels high, whatever the picture's size.
    if let RenderTarget::Image(picture) = target { 1080.0 * picture.scale_factor } else { 1080.0 }
}

/// Writes the labels over the picture, as `panels` does over the window's view.
fn letter(
    mut contexts: Query<&mut EguiContext, With<Letters>>,
    state: Res<State>,
    camera: Single<(&Camera, &Transform, &Projection), With<WorldCamera>>,
    mut lettering: Local<Lettering>,
    mut themed: Local<bool>,
) {
    let Ok(mut context) = contexts.single_mut() else { return };
    let ctx = context.get_mut();
    if !std::mem::replace(&mut *themed, true) {
        ui::apply_theme(ctx, state.panels);
        // The fonts are there from the next picture on.
        return;
    }
    let [x0, y0, x1, y1] = state.view_rect;
    let view = egui::Rect::from_min_max(egui::pos2(x0, y0), egui::pos2(x1, y1));
    let (camera, place, lens) = camera.into_inner();
    let (camera, place) = stage::from_the_middle(&state, camera, place, lens);
    annotate(ctx, &state, (&camera, &place.into()), Floating { view, above: None }, &mut lettering);
}

/// A picture's size with the longer side `long`, as wide for its height as the view is.
pub fn as_the_view(aspect: f32, long: u32) -> [u32; 2] {
    let short = |ratio: f32| ((long as f32 * ratio).round() as u32).max(16) & !1;
    if aspect >= 1.0 { [long, short(1.0 / aspect)] } else { [short(aspect), long] }
}
