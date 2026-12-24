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
//! config values first.

use super::*;
use bevy::render::RenderPlugin;
use bevy::winit::WinitPlugin;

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
        for (side, yaw, pitch) in SIDES {
            let path = out.join(format!("{}-{side}.png", stem(&name)));
            studio.shoot(yaw, pitch, near, &path);
            println!("{}", path.display());
        }
    }
}
