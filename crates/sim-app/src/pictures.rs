//! Pictures of the machines without a window: the app as `main` builds it, on the graphics card but without winit, its
//! 3D view read back into PNG files. Needs a graphics card, so it is run by hand:
//!
//! ```text
//! SIM_PICTURES=D:/out SIM_PICTURES_OF=<machine>,machines/<file>.toml cargo nextest run --cargo-profile quick -p sim-app
//!     --run-ignored only -E 'test(=pictures::every_machine_from_two_sides)'
//! ```
//!
//! `SIM_PICTURES_OF` leaves the others out, `SIM_PICTURES_AT` is the simulated second of the cycle (1 without it).
//! An active tool camera writes a synchronized `.inset.png` next to the main view.
//! `SIM_PICTURES_NEAR=motor:1:4` looks at the second motor from four times as near, `SIM_PICTURES_SET=a.b=1;c.d=2` sets
//! config values first, and `SIM_PICTURES_SHOW` switches the view's own (`show`). `SIM_PICTURES_EXPORT` makes each side's
//! picture as the export does too (`shoot`), beside the window's: `still`, `clear` (without a background), `bare` (without
//! marks), `lens` (with depth of field), `traced` (by the ray tracer, `SIM_PICTURES_PATHS=256` paths a pixel) or `film` (half a second of it as PNG files),
//! `SIM_PICTURES_SIZE=3840x2160` as large. `SIM_PICTURES_FRAMES=600` tells instead how long so many frames of the moving
//! machine take. Set SIM_PICTURES_TIMING_ONLY=1 to skip the PNG readback for these measurements.
//! The benchmark runs in a window of 2560 x 1440 (override with `SIM_PICTURES_WINDOW=3840x2160`). Run with `--cargo-profile
//! release` and nothing else at work.

use super::*;
mod compute;
mod visual;
use bevy::diagnostic::DiagnosticsStore;
use bevy::render::RenderPlugin;
use bevy::render::diagnostic::RenderDiagnosticsPlugin;
use bevy::render::render_resource::PollType;
use bevy::render::renderer::RenderDevice;
use bevy::winit::WinitPlugin;
use sim_app::film::Timing;

/// Yaw and pitch of the two sides, in the pictures' names.
const SIDES: [(&str, f32, f32); 2] = [("front", START_YAW, START_PITCH), ("back", START_YAW + 2.6, 0.45)];

/// How long each of Bevy's systems and passes took, where the app is built with `--features bevy/trace`.
mod spans {
    use bevy::log::tracing::{Subscriber, field, span};
    use bevy::log::tracing_subscriber::{Layer, Registry, layer::Context, registry::LookupSpan};
    use std::collections::HashMap;
    use std::sync::Mutex;
    use std::time::Instant;

    static TOOK: Mutex<Option<HashMap<String, (f64, usize)>>> = Mutex::new(None);

    /// Since the last call: name, ms in all, calls; the longest first.
    pub fn take() -> Vec<(String, f64, usize)> {
        let took = TOOK.lock().unwrap().replace(HashMap::new()).unwrap_or_default();
        let mut took: Vec<_> = took.into_iter().map(|(name, (ms, calls))| (name, ms, calls)).collect();
        took.sort_by(|a, b| b.1.total_cmp(&a.1));
        took
    }

    struct Name(String);
    struct Begun(Instant);

    impl field::Visit for Name {
        fn record_debug(&mut self, field: &field::Field, value: &dyn std::fmt::Debug) {
            if field.name() == "name" {
                self.0 = format!("{} {value:?}", self.0);
            }
        }
    }

    pub struct Clock;

    impl<S: Subscriber + for<'a> LookupSpan<'a>> Layer<S> for Clock {
        fn on_new_span(&self, of: &span::Attributes<'_>, id: &span::Id, ctx: Context<'_, S>) {
            let mut name = Name(of.metadata().name().to_string());
            of.record(&mut name);
            ctx.span(id).unwrap().extensions_mut().insert(name);
        }

        fn on_enter(&self, id: &span::Id, ctx: Context<'_, S>) {
            ctx.span(id).unwrap().extensions_mut().replace(Begun(Instant::now()));
        }

        fn on_exit(&self, id: &span::Id, ctx: Context<'_, S>) {
            let span = ctx.span(id).unwrap();
            let of = span.extensions();
            let (Some(Begun(at)), Some(Name(name))) = (of.get(), of.get()) else { return };
            if let Some(took) = TOOK.lock().unwrap().as_mut() {
                let sum = took.entry(name.clone()).or_default();
                *sum = (sum.0 + at.elapsed().as_secs_f64() * 1e3, sum.1 + 1);
            }
        }
    }

    pub fn layer(_: &mut bevy::app::App) -> Option<Box<dyn Layer<Registry> + Send + Sync>> {
        Some(Box::new(Clock))
    }
}

struct Studio(App);

use crate::frames::frame_times;

#[test]
fn frame_times_use_the_middle_pair_and_the_nearest_rank() {
    // Of 1 to 20 ms, half fall on either side of 10.5 ms; 19 of 20 finish within 19 ms.
    let times: Vec<_> = (1..=20).map(f64::from).collect();
    assert_eq!(frame_times(&times), (10.5, 19.0, 20.0));
    assert_eq!(frame_times(&times[..1]), (1.0, 1.0, 1.0));
    let times: Vec<_> = (1..=101).map(f64::from).collect();
    assert_eq!(frame_times(&times), (51.0, 96.0, 100.0));
}

impl Studio {
    fn of(model: Model, timed: bool) -> Self {
        let window: (u32, u32) = if timed { (2560, 1440) } else { (1800, 1000) };
        let window = std::env::var("SIM_PICTURES_WINDOW").map_or(window, |size| {
            let (w, h) = size.split_once('x').expect("WIDTHxHEIGHT");
            (w.parse().unwrap(), h.parse().unwrap())
        });
        println!("window {}x{}", window.0, window.1);
        let window = Window { resolution: window.into(), ..default() };
        let mut app = App::new();
        // The global logger (and the timing layer) outlives the first app.
        static LOGGING: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
        let plugins = DefaultPlugins
            .build()
            .disable::<WinitPlugin>()
            .set(RenderPlugin {
                synchronous_pipeline_compilation: true,
                render_creation: stage::card().into(),
                ..default()
            })
            .set(WindowPlugin { primary_window: Some(window), close_when_requested: false, ..default() });
        // Timed, its threads have the rank the app's have (`go_first` below).
        let plugins = if timed { plugins.set(crate::frames::workers()) } else { plugins };
        app.add_plugins(if LOGGING.swap(true, std::sync::atomic::Ordering::Relaxed) {
            plugins.disable::<bevy::log::LogPlugin>()
        } else {
            plugins.set(bevy::log::LogPlugin { custom_layer: spans::layer, ..default() })
        });
        add_app(&mut app, model);
        if timed {
            app.add_plugins(RenderDiagnosticsPlugin);
            crate::frames::go_first(&mut app);
        }
        app.finish();
        app.cleanup();
        Self(app)
    }

    fn state(&mut self) -> Mut<'_, State> {
        self.0.world_mut().resource_mut::<State>()
    }

    /// Frames until `done`, for ten minutes at most: the safety study gives way to all else that runs.
    fn until(&mut self, what: &str, done: impl Fn(&mut Self) -> bool) {
        let start = std::time::Instant::now();
        while !done(self) {
            assert!(start.elapsed().as_secs() < 600, "{what}: not within ten minutes");
            self.0.update();
            std::thread::sleep(std::time::Duration::from_millis(2));
        }
    }

    fn shoot(&mut self, yaw: f32, pitch: f32, near: Option<(&str, usize, f32)>, path: &std::path::Path) {
        let started = std::time::Instant::now();
        let mut state = self.state();
        (state.orbit.yaw, state.orbit.pitch, state.fit) = (yaw, pitch, true);
        self.until("the machine framed", |s| !s.state().fit);
        if let Some((id, nth, factor)) = near {
            let mut state = self.state();
            let at = state.model.scene.parts.iter().filter(|p| p.id == id).nth(nth).map(|p| to_bevy(p.pos));
            state.orbit.target = at.unwrap_or_else(|| panic!("no {id} number {nth}"));
            state.orbit.distance /= factor;
        }
        self.until("the camera at rest", |s| {
            let state = s.state();
            state.seen == Some(state.orbit)
        });
        if std::env::var_os("SIM_PICTURES_TIMING_ONLY").is_some() && std::env::var_os("SIM_PICTURES_FRAMES").is_some() {
            // Do not queue twelve identical full-resolution redraws for
            // an image that is never taken. Keep all transition time visible.
            self.0.update();
            println!("view preparation {:.2} ms", started.elapsed().as_secs_f64() * 1000.);
            return;
        }
        (0..12).for_each(|_| self.0.update());
        // The inset is a separate image composited by the UI. Capture
        // both cameras in the same frame and never save a dormant view.
        let inset = path.with_extension("inset.png");
        let world = self.0.world_mut();
        let target = world.query_filtered::<&RenderTarget, With<WorldCamera>>().single(world).unwrap().clone();
        let (camera, tool) =
            world.query_filtered::<(&Camera, &RenderTarget), With<ToolCamera>>().single(world).unwrap();
        let tool = camera.is_active.then(|| tool.clone());
        let both = tool.is_some();
        let _ = std::fs::remove_file(path);
        // With its scale: a target of another scale is another one, which nobody draws.
        // The observer outlives this call and owns its destination.
        let destination = path.to_path_buf();
        world.spawn(Screenshot(target)).observe(save_to_disk(destination));
        if let Some(tool) = tool {
            let _ = std::fs::remove_file(&inset);
            world.spawn(Screenshot(tool)).observe(save_to_disk(inset.clone()));
        }
        self.until("the picture", |_| path.is_file() && (!both || inset.is_file()));
        (0..3).for_each(|_| self.0.update());
    }

    /// What the view is made of: how many meshes are drawn, how many different ones (equal ones are drawn in one go), and
    /// their triangles.
    fn counted(&mut self) -> String {
        let world = self.0.world_mut();
        let mut drawn = world.query::<(&Mesh3d, &InheritedVisibility)>();
        let meshes = world.resource::<Assets<Mesh>>();
        let (mut count, mut triangles, mut known) = (0, 0, std::collections::HashSet::new());
        for (mesh, _) in drawn.iter(world).filter(|(_, seen)| seen.get()) {
            count += 1;
            known.insert(mesh.id());
            let of = |m: &Mesh| m.try_indices().map_or(m.count_vertices(), |i| i.len()) / 3;
            triangles += meshes.get(&mesh.0).map_or(0, of);
        }
        format!("{count} meshes, {} different, {triangles} triangles", known.len())
    }

    /// The window includes panels. Report the actual 3D target and its
    /// sampling scale outside the measured interval, also in timing-only runs.
    fn report_target(&mut self, phase: &str) {
        let world = self.0.world_mut();
        let target = world.query_filtered::<&RenderTarget, With<WorldCamera>>().single(world).unwrap();
        let RenderTarget::Image(picture) = target else { panic!("no 3D target") };
        let size = world.resource::<Assets<Image>>().get(&picture.handle).unwrap().size();
        println!("target {phase} {}x{} scale {:.3}", size.x, size.y, picture.scale_factor);
    }

    /// Prints how long `count` frames of the running machine take until the graphics card is done with each, and the card's
    /// own time for them, pass by pass, which other work on the processor does not change.
    fn pace(&mut self, count: usize) {
        let card = self.0.world().resource::<RenderDevice>().clone();
        // Camera setup and optional readback queue several unmetered frames.
        // Account for their GPU work separately before starting the moving view.
        let queued = std::time::Instant::now();
        card.poll(PollType::wait_indefinitely()).unwrap();
        println!("setup GPU wait {:.2} ms", queued.elapsed().as_secs_f64() * 1e3);
        self.report_target("setup");
        self.state().model.set_paused(false);
        let frame = |app: &mut App| {
            let started = std::time::Instant::now();
            app.update();
            card.poll(PollType::wait_indefinitely()).unwrap();
            started.elapsed().as_secs_f64() * 1e3
        };
        let mut transition = None;
        let warm: Vec<_> = (1..=60)
            .map(|index| {
                let time = frame(&mut self.0);
                if transition.is_none() && self.state().adaptive.share() < 1.0 {
                    transition = Some(index);
                }
                time
            })
            .collect();
        let reduced_at_start = self.state().adaptive.share() < 1.0;
        self.report_target("start");
        // A short benchmark must not report a screenshot readback as its worst UI frame.
        // The UI's start-to-start samples end one frame earlier than the GPU waits.
        self.0.world_mut().resource_mut::<frames::FrameTimes>().clear();
        let t0 = self.state().model.scene.time;
        let speed = self.state().model.speed;
        let started = std::time::Instant::now();
        spans::take();
        let mut took: Vec<f64> = (0..count).map(|_| frame(&mut self.0)).collect();
        let elapsed = started.elapsed().as_secs_f64();
        let progress = self.state().model.scene.time - t0;
        self.report_target("end");
        let lag = elapsed * speed - progress;
        let (warming_late, warming_streak) = frames::late_frames(warm.iter().copied());
        let (slowest, warming_max) = warm.iter().enumerate().max_by(|a, b| a.1.total_cmp(b.1)).unwrap();
        println!(
            "warm-up: slowest frame {}, first reduced frame {transition:?}, frame times in ms {warm:.2?}",
            slowest + 1
        );
        println!(
            "warm-up: max {warming_max:.2} ms, over 1/60 s: {warming_late}/60, longest late streak {warming_streak}, reduced {reduced_at_start}"
        );
        let (late, streak) = frames::late_frames(took.iter().copied());
        println!(
            "wall {elapsed:.4} s, scene {progress:.4} s, requested {speed}x, lag {lag:.4} s, longest late streak {streak}, reduced {}",
            self.state().adaptive.share() < 1.0
        );
        let median = |of: &[f64]| {
            let mut of = of.to_vec();
            of.sort_by(f64::total_cmp);
            frame_times(&of).0
        };
        // Whether it gets slower as it runs.
        let quarters: Vec<String> = took.chunks(count.div_ceil(4)).map(|q| format!("{:.2}", median(q))).collect();
        took.sort_by(f64::total_cmp);
        let (median, p95, p99) = frame_times(&took);
        let worst = took[count - 1];
        println!(
            "frames: median {median:.2} ms, 95 % within {p95:.2} ms, 99 % within {p99:.2} ms, max {worst:.2} ms, over 1/60 s: {late}/{count}"
        );
        println!("by quarters of the run: {} ms", quarters.join(", "));
        println!("{}", frames::text(self.0.world().resource(), "UI start intervals, ms", &|key| key.to_string()));
        for (what, ms, calls) in spans::take().into_iter().take(45) {
            println!("{:9.3} ms {:6.1} x {what}", ms / count as f64, calls as f64 / count as f64);
        }
        self.state().model.set_paused(true);
        let passes = self.0.world().resource::<DiagnosticsStore>().iter();
        let mut passes: Vec<(f64, &str)> = passes // Not those of a pass that no longer runs.
            .filter(|d| d.measurement().is_some_and(|m| m.time > started))
            .filter_map(|d| Some((d.average()?, d.path().as_str().strip_suffix("/elapsed_gpu")?)))
            .collect();
        passes.sort_by(|a, b| b.0.total_cmp(&a.0));
        let most: Vec<String> = passes.iter().take(9).map(|(ms, pass)| format!("{pass} {ms:.2}")).collect();
        println!("card: {:.2} ms: {}", passes.iter().map(|p| p.0).sum::<f64>(), most.join(", "));
    }
}

/// What `SIM_PICTURES_SHOW` asks for: `section=y:0.1` (the axis and where, in m; `-y` takes the other side away),
/// `only=motor:0`, `hide=motor:0`, and any of `xray`, `forces`, `travel`, `planned`, `grid`, `triad`, `reach`, `ability`,
/// `ortho`, `light`, `stress`, `warmth`, `blur`, `steady`, `rays`, `low`, `medium`, `high`,
/// `engagement`, `axial`, `compare=a.b:1` (a second run with that value; needs `SIM_PICTURES_MOVING`), `inset=top`, `explode=motor:0,y,0.1` (offset in metres),
/// `around=hall,cabinet,fence,person`.
fn show(words: &str, overlays: &mut ui::Overlays, shown: &mut shown::Shown, parts: &[Part]) {
    for word in words.split(';').filter(|w| !w.is_empty()) {
        let (what, value) = word.split_once('=').unwrap_or((word, ""));
        let part = |value: &str| {
            let (id, nth) = value.split_once(':').unwrap_or((value, "0"));
            let id = parts.iter().map(|p| p.id).find(|p| *p == id).unwrap_or_else(|| panic!("no part {id}"));
            (id, nth.parse().unwrap())
        };
        match what {
            "section" => {
                let (axis, at) = value.split_once(':').unwrap();
                let (before, axis) = axis.strip_prefix('-').map_or((true, axis), |axis| (false, axis));
                let axis = "xyz".find(axis).unwrap();
                overlays.section = Some(section::Section { axis, at: at.parse().unwrap(), before });
            }
            "only" => *shown = shown::Shown::alone(part(value)),
            "hide" => shown.show(part(value), false),
            "engagement" => overlays.engagement = true,
            "axial" => overlays.axial = true,
            "inset" => {
                let views = ["oblique", "front", "right", "top"];
                overlays.inset_view = views.iter().position(|v| *v == value).expect("inset view") as u8;
                overlays.tool_view = true;
            }
            "explode" => {
                let [key, axis, distance]: [&str; 3] =
                    value.split(',').collect::<Vec<_>>().try_into().expect("part,axis,metres");
                let axis = ["x", "y", "z"].iter().position(|v| *v == axis).expect("axis");
                let metres: f64 = distance.parse().expect("offset in metres");
                assert!(metres.is_finite());
                overlays.explode = Some(mechanism::Explode { key: part(key), axis, metres });
            }
            "xray" => overlays.xray = true,
            "forces" => overlays.forces = true,
            "travel" => overlays.travel = true,
            "planned" => overlays.planned = true,
            "grid" => overlays.grid = true,
            "triad" => overlays.triad = true,
            "reach" => overlays.reach = true,
            "ability" => overlays.ability = Some(sim_components::ability::Quantity::Force),
            "ortho" => overlays.ortho = true,
            "stress" => overlays.field = Field::Stress,
            "warmth" => overlays.field = Field::Temperature,
            "settled" => overlays.field = Field::Settled,
            "blur" => overlays.blur = true,
            "steady" => overlays.steady = true,
            "rays" => overlays.rays = true,
            // The caller's: the panels', and a second run.
            "light" | "compare" => (),
            "around" => overlays.around = hall::Surroundings::named(value),
            "medium" => overlays.quality = Quality::Medium,
            "low" => overlays.quality = Quality::Low,
            "high" => overlays.quality = Quality::High,
            "adaptive" => overlays.adaptive = true,
            _ => panic!("SIM_PICTURES_SHOW: {what}?"),
        }
    }
}

fn subjects() -> Vec<(String, Option<String>)> {
    let files = concat!(env!("CARGO_MANIFEST_DIR"), "/../../machines");
    let mut files: Vec<String> =
        std::fs::read_dir(files).unwrap().map(|f| f.unwrap().path().to_string_lossy().into_owned()).collect();
    files.retain(|f| f.ends_with(".toml"));
    files.sort();
    let stem = |f: &str| std::path::Path::new(f).file_stem().unwrap().to_string_lossy().into_owned();
    let mut subjects: Vec<(String, Option<String>)> = MACHINES.iter().map(|m| (m.id.to_string(), None)).collect();
    subjects.extend(files.into_iter().map(|f| (format!("machines/{}.toml", stem(&f)), Some(f))));
    subjects
}

#[test]
#[ignore = "draws on the graphics card; run by hand"]
fn every_machine_from_two_sides() {
    let env = |name: &str| std::env::var(name).ok();
    let out = std::path::PathBuf::from(env("SIM_PICTURES").expect("SIM_PICTURES names the folder for the pictures"));
    std::fs::create_dir_all(&out).unwrap();
    let mut subjects = subjects();
    let wanted = env("SIM_PICTURES_OF");
    let wanted: Option<Vec<&str>> = wanted.as_deref().map(|w| w.split(',').collect());
    subjects.retain(|(name, _)| wanted.as_ref().is_none_or(|w| w.contains(&name.as_str())));
    assert!(!subjects.is_empty(), "no machine of {wanted:?}");
    let at: f64 = env("SIM_PICTURES_AT").map_or(1.0, |t| t.parse().unwrap());
    if let Some(config) = env("SIM_PICTURES_CONFIG") {
        assert_eq!(subjects.len(), 1, "one machine per explicit config");
        subjects[0].1 = Some(config);
    }
    let near = env("SIM_PICTURES_NEAR");
    let near = near.as_deref().map(|n| {
        let mut of = n.split(':');
        let mut next = || of.next().expect("part:number:times");
        (next(), next().parse().unwrap(), next().parse().unwrap())
    });
    let sets: Vec<String> = env("SIM_PICTURES_SET").map_or(vec![], |s| s.split(';').map(str::to_string).collect());
    let (shows, export) = (env("SIM_PICTURES_SHOW"), env("SIM_PICTURES_EXPORT"));
    let frames =
        env("SIM_PICTURES_FRAMES").map(|n| n.parse::<std::num::NonZeroUsize>().expect("positive frame count").get());
    let size = env("SIM_PICTURES_SIZE").unwrap_or("1920x1080".into());
    let size = size.split_once('x').map(|(w, h)| [w.parse().unwrap(), h.parse().unwrap()]).expect("WIDTHxHEIGHT");
    let names = subjects.iter().map(|(name, _)| picture_name(name)).collect::<std::collections::BTreeSet<_>>();
    assert_eq!(names.len(), subjects.len(), "a machine file would overwrite a built-in picture");
    for (name, file) in subjects {
        let picture = picture_name(&name);
        let entry = MACHINES.iter().copied().find(|m| m.id == name).unwrap_or(MACHINES[0]);
        // The interactive open runs in the background. A fixed pose or a
        // parameter override must already refer to the requested machine.
        let mut model = if let Some(file) = &file {
            let opened = Model::of_start_file(file, "en");
            assert_eq!(&opened.file, file, "could not load {file}");
            if env("SIM_PICTURES_CONFIG").is_some() {
                assert_eq!(opened.entry.id, name);
            }
            opened
        } else {
            Model::new(entry, "en")
        };
        model.set_at_start(&sets).unwrap();
        assert!(at.is_finite() && at >= 0.0);
        // Pausing a live model after constructing it can be several steps
        // late. Even the smallest positive temperature rise changes the
        // finish of a thermally highlighted part. Use the film clock for
        // stills, and keep the live worker for motion and timing trials.
        let paused = env("SIM_PICTURES_MOVING").is_none();
        let fixed = paused && frames.is_none();
        if fixed {
            let (mut still, mut driver) = Model::of_sitting(model.sitting()).unwrap();
            if at > 0.0 {
                still.perform();
            }
            still.scene = driver.scene_at(at, still.exaggeration);
            model = still;
        } else if at == 0.0 {
            model.set_paused(true);
        }
        println!("subject {picture}");
        let mut studio = Studio::of(model, frames.is_some());
        studio.until("the first scene", |s| s.state().bounds.is_some());
        if !fixed && at > 0.0 {
            studio.state().model.set_paused(false);
            studio.state().model.command(sim_components::Command::StartCycle);
            studio.until("the cycle", |s| s.state().model.scene.time >= at);
        }
        studio.state().model.set_paused(true);
        if let Some(words) = &shows {
            let mut state = studio.state();
            let state = &mut *state;
            state.panels.light = words.split(';').any(|w| w == "light");
            show(words, &mut state.overlays, &mut state.shown, &state.model.scene.parts);
            if state.overlays.around.fence {
                let model = &mut state.model;
                model.views.start(sim_app::search_views::ViewJob::Safety, model.entry, &model.config, &model.inputs);
                studio.until("the fence's distance", |s| hall::distance(&s.state().model).is_some());
            }
        }
        // For what only a moving machine has: motion blur, edges smoothed over time.
        studio.state().model.set_paused(paused);
        if let Some(value) = shows.as_deref().and_then(|w| w.split(';').find_map(|w| w.strip_prefix("compare="))) {
            start_ghost(&mut studio.state(), Other::Value(value.replace(':', " = ")));
            studio.until("the compared run in step", |s| {
                s.state().ghost.as_ref().is_some_and(|g| g.matched.is_some_and(|m| m.1))
            });
        }
        for (side, yaw, pitch) in SIDES {
            let path = out.join(format!("{picture}-{side}.png"));
            studio.until("the bodies worked out", |s| !s.state().model.working());
            studio.shoot(yaw, pitch, near, &path);
            if fixed && at == 0.0 {
                assert_eq!(studio.state().drawn.time, 0.0, "{picture} advanced before capture");
            }
            if frames.is_some() && env("SIM_PICTURES_TIMING_ONLY").is_some() {
                println!("{name}-{side}: {}", studio.counted());
            } else {
                println!("{}: {}", path.display(), studio.counted());
            }
            if let Some(count) = frames {
                studio.pace(count);
            }
            let Some(how) = &export else { continue };
            let path = out.join(format!("{picture}-{side}-{how}.png"));
            let what = match how.as_str() {
                "traced" => {
                    shoot::What::Traced { at, paths: env("SIM_PICTURES_PATHS").map_or(256, |n| n.parse().unwrap()) }
                }
                "film" => shoot::What::Film {
                    timing: Timing { start: at, length: 0.5, speed: 1.0, fps: 30, samples: 16, open: 1.0 },
                    ffmpeg: None,
                },
                _ => shoot::What::Still { at, samples: shoot::STILL_SAMPLES },
            };
            let look = shoot::Look::of(&studio.state());
            let (marks, clear) = (how != "bare", how == "clear");
            let started = std::time::Instant::now();
            let said = shoot::make(
                shoot::Order { look, size, marks, clear, lens: how == "lens", path, what },
                &Default::default(),
            );
            println!("{said:?} in {:.1} s", started.elapsed().as_secs_f64());
            said.unwrap();
        }
    }
}

/// Live ray tracing switched on and off, with all that stands against it coming and going, on a running machine: no error
/// of the graphics card (which ends the app), and no panic on one of the renderer's threads (which does not). On a card
/// that cannot trace rays the view is drawn as ever.
#[test]
#[ignore = "draws on the graphics card; run by hand"]
fn ray_tracing_comes_and_goes() {
    static PANICKED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
    let before = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |why| {
        PANICKED.store(true, std::sync::atomic::Ordering::Relaxed);
        before(why);
    }));
    let mut studio = Studio::of(Model::new(MACHINES[0], "en"), false);
    studio.until("the first scene", |s| s.state().bounds.is_some());
    studio.state().model.set_paused(false);
    let section = section::Section { axis: 1, at: 0.0, before: false };
    let turns: [(&str, fn(&mut ui::Overlays, section::Section)); 10] = [
        ("on", |o, _| o.rays = true),
        ("the tool's view", |o, _| o.tool_view = true),
        ("over time", |o, _| (o.steady, o.blur) = (true, true)),
        ("a section", |o, s| o.section = Some(s)),
        ("whole again", |o, _| o.section = None),
        ("parallel", |o, _| o.ortho = true),
        ("perspective", |o, _| (o.ortho, o.steady) = (false, false)),
        ("high", |o, _| o.quality = Quality::High),
        ("off", |o, _| o.rays = false),
        ("on again, see-through", |o, _| (o.rays, o.xray, o.reach) = (true, true, true)),
    ];
    for (what, turn) in turns {
        turn(&mut studio.state().overlays, section);
        (0..20).for_each(|_| studio.0.update());
        let state = studio.state();
        println!("{what}: traced {}", live::on(&state));
        assert_eq!(
            live::on(&state),
            state.can_trace && state.overlays.rays && !state.overlays.ortho && state.overlays.section.is_none()
        );
        assert!(!PANICKED.load(std::sync::atomic::Ordering::Relaxed), "{what}");
    }
}

/// A machine file and a registered machine can have the same stem.
fn picture_name(name: &str) -> String {
    name.strip_prefix("machines/")
        .and_then(|f| f.strip_suffix(".toml"))
        .map_or_else(|| name.to_owned(), |id| format!("file-{id}"))
}

#[test]
fn picture_names_preserve_both_kinds_of_machine() {
    assert_ne!(picture_name("axis"), picture_name("machines/axis.toml"));
}

/// Keep one real renderer and window model alive while cycling the registry.
/// A fresh process per machine would hide retained meshes, textures or jobs.
/// Run through tools/soak.ps1, which also samples process memory and handles.
#[test]
#[ignore = "wall-clock endurance test on a GPU"]
fn repeated_machine_changes_in_one_renderer() {
    use std::time::{Duration, Instant};
    let read = |key: &str, default: usize| {
        std::env::var(key).map_or(default, |v| v.parse::<std::num::NonZeroUsize>().expect("positive integer").get())
    };
    let seconds = Duration::from_secs(read("SIM_SOAK_SECONDS", 50) as u64);
    let repeat = read("SIM_SOAK_ROUNDS", 4);
    let selected = std::env::var("SIM_SOAK_OF").ok();
    let machines = match selected.as_deref().filter(|s| !s.is_empty()) {
        Some(ids) => ids
            .split(',')
            .map(|id| MACHINES.iter().copied().find(|m| m.id == id).expect("registered machine"))
            .collect::<Vec<_>>(),
        None => MACHINES[..read("SIM_SOAK_MACHINES", MACHINES.len())].to_vec(),
    };
    let machines = &machines[..];
    sim_components::analysis::set_max_threads(2);
    let start = Instant::now();
    let mut studio = Studio::of(Model::new(machines[0], "en"), false);
    let card = studio.0.world().resource::<RenderDevice>().clone();
    println!(
        "soak,elapsed_s,round,machine,load_ms,scene_s,frames,median_ms,p95_ms,p99_ms,max_ms,samples,meshes,images,materials,analysis,cache_items,cache_bytes,entities,card_used,card_reserved"
    );
    let mut held = Vec::new();
    for round in 1..=repeat {
        for &entry in machines {
            let switch = Instant::now();
            if round > 1 || entry.id != machines[0].id {
                switch_machine(&mut studio.state(), entry);
            }
            studio.until("load", |s| s.state().model.opening().is_none() && s.state().bounds.is_some());
            assert_eq!(studio.state().model.entry.id, entry.id);
            studio.state().overlays.planned = true;
            studio.state().model.set_paused(false);
            studio.state().model.command(Command::StartCycle);
            studio.until("first sample", |s| s.state().model.scene.time > 0.0);
            let load_ms = switch.elapsed().as_secs_f64() * 1e3;
            let begin = Instant::now();
            let mut took = Vec::new();
            studio.state().model.run_analysis(Analysis::Cycle);
            while begin.elapsed() < seconds {
                let frame = Instant::now();
                studio.0.update();
                card.poll(PollType::wait_indefinitely()).unwrap();
                took.push(frame.elapsed().as_secs_f64() * 1e3);
                // Leave the GPU available for interactive work between samples.
                std::thread::sleep(Duration::from_millis(80).saturating_sub(frame.elapsed()));
            }
            took.sort_by(f64::total_cmp);
            let (median, p95, p99) = frame_times(&took);
            let world = studio.0.world();
            // What the card's memory is used for, and what the driver's blocks hold of it: blocks that stay while little is
            // used in them grow the second number alone, a leak both. 0 where the driver has no such report.
            let report = card.wgpu_device().generate_allocator_report();
            let (used, reserved) =
                report.as_ref().map_or((0, 0), |r| (r.total_allocated_bytes, r.total_reserved_bytes));
            let mut by_name = std::collections::BTreeMap::<String, i64>::new();
            for a in report.iter().flat_map(|r| &r.allocations) {
                *by_name.entry(a.name.clone()).or_default() += a.size as i64;
            }
            held.push(by_name);
            let model = &world.resource::<State>().model;
            let scene = model.scene.time;
            assert!(scene > 0. && scene.is_finite() && !model.history.is_empty(), "{}", entry.id);
            println!(
                "soak,{:.3},{round},{},{load_ms:.3},{scene:.4},{},{median:.3},{p95:.3},{p99:.3},{:.3},{},{},{},{},{},{},{},{},{used},{reserved}",
                start.elapsed().as_secs_f64(),
                entry.id,
                took.len(),
                took.last().unwrap(),
                model.history.len(),
                world.resource::<Assets<Mesh>>().len(),
                world.resource::<Assets<Image>>().len(),
                world.resource::<Assets<StandardMaterial>>().len(),
                model.cycle_report.is_some(),
                world.resource::<crate::look::Solids>().retained().0,
                world.resource::<crate::look::Solids>().retained().1,
                world.entities().count_spawned()
            );
        }
    }
    // The first machine in the last round against the second, the first warm one: by the names of what holds the memory.
    if let Some(warm) = held.get(machines.len()).filter(|_| repeat > 2) {
        let last = &held[(repeat - 1) * machines.len()];
        let mut grown: Vec<(i64, &String)> =
            last.iter().map(|(name, size)| (size - warm.get(name).unwrap_or(&0), name)).filter(|g| g.0 != 0).collect();
        grown.sort();
        grown.iter().rev().take(12).for_each(|(bytes, name)| println!("card memory {bytes:+} bytes: {name}"));
    }
}
