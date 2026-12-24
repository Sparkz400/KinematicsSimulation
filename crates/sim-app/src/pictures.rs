//! Pictures of the machines without a window: the app as `main` builds it, on the graphics card but without winit, its
//! 3D view read back into PNG files. Needs a graphics card, so it is run by hand:
//!
//! ```text
//! SIM_PICTURES=D:/out SIM_PICTURES_OF=<machine>,machines/<file>.toml cargo nextest run --cargo-profile quick -p sim-app
//!     --run-ignored only -E 'test(=pictures::every_machine_from_two_sides)'
//! ```
//!
//! `SIM_PICTURES_OF` leaves the others out, `SIM_PICTURES_AT` is the simulated second of the cycle (1 without it),
//! `SIM_PICTURES_NEAR=motor:1:4` looks at the second motor from four times as near, `SIM_PICTURES_SET=a.b=1;c.d=2` sets
//! config values first, and `SIM_PICTURES_SHOW` switches the view's own (`show`). `SIM_PICTURES_EXPORT` makes each side's
//! picture as the export does too (`shoot`), beside the window's: `still`, `clear` (without a background), `bare` (without
//! marks), `traced` (by the ray tracer, `SIM_PICTURES_PATHS=256` paths a pixel) or `film` (half a second of it as PNG files),
//! `SIM_PICTURES_SIZE=3840x2160` as large.

use super::*;
use bevy::render::RenderPlugin;
use bevy::winit::WinitPlugin;
use sim_app::film::Timing;

/// Yaw and pitch of the two sides, in the pictures' names.
const SIDES: [(&str, f32, f32); 2] = [("front", START_YAW, START_PITCH), ("back", START_YAW + 2.6, 0.45)];

struct Studio(App);

impl Studio {
    fn of(model: Model) -> Self {
        let window = Window { resolution: (1800u32, 1000u32).into(), ..default() };
        let mut app = App::new();
        app.add_plugins(
            DefaultPlugins
                .build()
                .disable::<WinitPlugin>()
                .set(RenderPlugin { synchronous_pipeline_compilation: true, ..default() })
                .set(WindowPlugin { primary_window: Some(window), close_when_requested: false, ..default() }),
        );
        add_app(&mut app, model);
        app.finish();
        app.cleanup();
        Self(app)
    }

    fn state(&mut self) -> Mut<'_, State> {
        self.0.world_mut().resource_mut::<State>()
    }

    /// Frames until `done`, for a minute at most.
    fn until(&mut self, what: &str, done: impl Fn(&mut Self) -> bool) {
        let start = std::time::Instant::now();
        while !done(self) {
            assert!(start.elapsed().as_secs() < 60, "{what}: not within a minute");
            self.0.update();
            std::thread::sleep(std::time::Duration::from_millis(2));
        }
    }

    fn shoot(&mut self, yaw: f32, pitch: f32, near: Option<(&str, usize, f32)>, path: &std::path::Path) {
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
        (0..12).for_each(|_| self.0.update());
        let world = self.0.world_mut();
        let target = world.query_filtered::<&RenderTarget, With<WorldCamera>>().single(world).unwrap().clone();
        let RenderTarget::Image(picture) = target else { panic!("the view is drawn into the window") };
        let _ = std::fs::remove_file(path);
        world.spawn(Screenshot::image(picture.handle)).observe(save_to_disk(std::path::PathBuf::from(path)));
        self.until("the picture", |_| path.is_file());
        (0..3).for_each(|_| self.0.update());
    }
}

/// What `SIM_PICTURES_SHOW` asks for: `section=y:0.1` (the axis and where, in m; `-y` takes the other side away),
/// `only=motor:0`, `hide=motor:0`, and any of `xray`, `forces`, `travel`, `planned`, `grid`, `triad`, `reach`, `ability`,
/// `ortho`, `low`, `high`.
fn show(words: &str, overlays: &mut ui::Overlays, shown: &mut shown::Shown, parts: &[Part]) {
    for word in words.split(';').filter(|w| !w.is_empty()) {
        let (what, value) = word.split_once('=').unwrap_or((word, ""));
        let part = || {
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
            "only" => *shown = shown::Shown::alone(part()),
            "hide" => shown.show(part(), false),
            "xray" => overlays.xray = true,
            "forces" => overlays.forces = true,
            "travel" => overlays.travel = true,
            "planned" => overlays.planned = true,
            "grid" => overlays.grid = true,
            "triad" => overlays.triad = true,
            "reach" => overlays.reach = true,
            "ability" => overlays.ability = Some(sim_components::ability::Quantity::Force),
            "ortho" => overlays.ortho = true,
            "low" => overlays.quality = Quality::Low,
            "high" => overlays.quality = Quality::High,
            _ => panic!("SIM_PICTURES_SHOW: {what}?"),
        }
    }
}

#[test]
#[ignore = "draws on the graphics card; run by hand"]
fn every_machine_from_two_sides() {
    let env = |name: &str| std::env::var(name).ok();
    let out = std::path::PathBuf::from(env("SIM_PICTURES").expect("SIM_PICTURES names the folder for the pictures"));
    std::fs::create_dir_all(&out).unwrap();
    let files = concat!(env!("CARGO_MANIFEST_DIR"), "/../../machines");
    let mut files: Vec<String> =
        std::fs::read_dir(files).unwrap().map(|f| f.unwrap().path().to_string_lossy().into_owned()).collect();
    files.retain(|f| f.ends_with(".toml"));
    files.sort();
    let stem = |f: &str| std::path::Path::new(f).file_stem().unwrap().to_string_lossy().into_owned();
    let mut subjects: Vec<(String, Option<String>)> = MACHINES.iter().map(|m| (m.id.to_string(), None)).collect();
    subjects.extend(files.into_iter().map(|f| (format!("machines/{}.toml", stem(&f)), Some(f))));
    let wanted = env("SIM_PICTURES_OF");
    let wanted: Option<Vec<&str>> = wanted.as_deref().map(|w| w.split(',').collect());
    subjects.retain(|(name, _)| wanted.as_ref().is_none_or(|w| w.contains(&name.as_str())));
    assert!(!subjects.is_empty(), "no machine of {wanted:?}");
    let at: f64 = env("SIM_PICTURES_AT").map_or(1.0, |t| t.parse().unwrap());
    let near = env("SIM_PICTURES_NEAR");
    let near = near.as_deref().map(|n| {
        let mut of = n.split(':');
        let mut next = || of.next().expect("part:number:times");
        (next(), next().parse().unwrap(), next().parse().unwrap())
    });
    let sets: Vec<String> = env("SIM_PICTURES_SET").map_or(vec![], |s| s.split(';').map(str::to_string).collect());
    let (shows, export) = (env("SIM_PICTURES_SHOW"), env("SIM_PICTURES_EXPORT"));
    let size = env("SIM_PICTURES_SIZE").unwrap_or("1920x1080".into());
    let size = size.split_once('x').map(|(w, h)| [w.parse().unwrap(), h.parse().unwrap()]).expect("WIDTHxHEIGHT");
    for (name, file) in subjects {
        let entry = MACHINES.iter().copied().find(|m| m.id == name).unwrap_or(MACHINES[0]);
        let mut model = Model::new(entry, "en");
        if let Some(file) = &file {
            model.open_config(file);
        }
        model.set_at_start(&sets).unwrap();
        let mut studio = Studio::of(model);
        studio.until("the first scene", |s| s.state().bounds.is_some());
        studio.state().model.set_paused(false);
        studio.state().model.command(sim_components::Command::StartCycle);
        studio.until("the cycle", |s| s.state().model.scene.time >= at);
        studio.state().model.set_paused(true);
        if let Some(words) = &shows {
            let mut state = studio.state();
            let state = &mut *state;
            show(words, &mut state.overlays, &mut state.shown, &state.model.scene.parts);
        }
        for (side, yaw, pitch) in SIDES {
            let path = out.join(format!("{}-{side}.png", stem(&name)));
            studio.until("the bodies worked out", |s| !s.state().model.working());
            studio.shoot(yaw, pitch, near, &path);
            println!("{}", path.display());
            let Some(how) = &export else { continue };
            let path = out.join(format!("{}-{side}-{how}.png", stem(&name)));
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
            let said = shoot::make(shoot::Order { look, size, marks, clear, path, what }, &Default::default());
            println!("{said:?} in {:.1} s", started.elapsed().as_secs_f64());
            said.unwrap();
        }
    }
}
