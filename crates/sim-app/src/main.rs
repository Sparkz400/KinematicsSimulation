//! The app window: a 3D view built from the machine's scene description, next to the panels.
//! It knows no machine; it draws whatever parts the selected machine describes.

// A program with a window: no console opens beside it (`sim_app::terminal`). Built for developing it keeps its own.
#![cfg_attr(all(windows, not(debug_assertions), not(test)), windows_subsystem = "windows")]

mod access;
mod belt;
mod cad_files;
mod cad_view;
mod desk;
mod field;
mod frame;
mod frames;
mod ghost;
mod hall;
mod keys;
mod labels;
mod lines;
mod live;
mod look;
mod loop_view;
mod maker_cad;
mod marks;
mod measure;
mod mechanism;
mod motion;
mod orbit;
mod person;
#[cfg(test)]
mod pictures;
mod plots_window;
mod reach_view;
mod section;
mod shoot;
mod shown;
mod solid;
mod sound;
mod space_mouse;
mod stage;
mod stand;
mod thin;
mod traced;
mod trail;
mod ui;
mod views;
#[cfg(test)]
mod window_tests;

use bevy::asset::RenderAssetUsages;
use bevy::asset::io::file::FileAssetReader;
use bevy::camera::visibility::RenderLayers;
use bevy::camera::{Hdr, OrthographicProjection, Projection, RenderTarget, ScalingMode};
use bevy::input::gestures::PinchGesture;
use bevy::input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll, MouseScrollUnit};
use bevy::light::{CascadeShadowConfigBuilder, NotShadowCaster};
use bevy::mesh::PrimitiveTopology;
use bevy::picking::mesh_picking::ray_cast::{MeshRayCast, MeshRayCastSettings};
use bevy::post_process::bloom::Bloom;
use bevy::prelude::*;
use bevy::render::RenderPlugin;
use bevy::render::diagnostic::RenderDiagnosticsPlugin;
use bevy::render::render_resource::{
    Extent3d, TextureDimension, TextureFormat, TextureViewDescriptor, TextureViewDimension,
};
use bevy::render::view::Tonemapping;
use bevy::render::view::screenshot::{Screenshot, save_to_disk};
use bevy::window::{PresentMode, PrimaryWindow};
use bevy::winit::{UpdateMode, WinitSettings};
use bevy::world_serialization::{WorldAsset, WorldAssetRoot};
use bevy_egui::{
    EguiContexts, EguiGlobalSettings, EguiPlugin, EguiPreUpdateSet, EguiPrimaryContextPass, EguiTextureHandle,
    EguiUserTextures, PrimaryEguiContext, egui,
};
use cad_files::MeshSource;
use field::Field;
use ghost::{Ghost, GhostPart, Other, end_ghost, keep_ghost, start_ghost, sync_ghost};
use look::{Design, Drawn, Solids, Textures};
use orbit::Orbit;
use sim_app::cad::CadAction;
use sim_app::design::TakeOver;
use sim_app::model::{Analysis, Draw, Job, JobRef, Message, Model, Opened, answer};
use sim_app::practice::{File, PracticeAction};
use sim_app::project::ProjectAction;
use sim_app::replay::{self, Scenes};
use sim_app::runs::{History, RunKind, Units, trail_until};
use sim_app::search_views::ViewJob;
use sim_app::session::{Event, Request, Session, TrailPoint};
use sim_app::settings::{self, SavedView, Settings};
use sim_app::{crash, numbers, places, terminal, video};
use sim_components::Command;
use sim_components::analysis::{Window as Mark, set_window};
use sim_core::{Config, Part, Scene, Shape};
use sim_machines::{LANGUAGES, MACHINES};
use solid::Skin;
use stage::{Quality, Stage};
use ui::Action;

#[derive(Resource)]
struct State {
    model: Model,
    /// Where the camera is to be, which the mouse and the view buttons set, and where it is on its way there; `None` until
    /// it is put there at once (a new machine).
    orbit: Orbit,
    seen: Option<Orbit>,
    /// The entities drawing the scene's parts, in the scene's order, with the part ids they were made for.
    parts: Vec<(Entity, Handle<StandardMaterial>)>,
    part_ids: Vec<&'static str>,
    /// The colour each part is drawn in and whether it has a meaning, by which belts and lines are coloured (`sync_scene`).
    tints: Vec<(Color, bool)>,
    /// The floor under the machine, placed when the machine's first scene arrives: its entity, the middle of its
    /// top and how wide it is.
    floor: Option<(Entity, Vec3, f32)>,
    /// The box the machine's parts filled when its first scene arrived, which the camera frames.
    bounds: Option<(Vec3, Vec3)>,
    /// The corners of all the parts wherever the axes take them, and of the stand's (`stand`): what the camera frames.
    outline: Vec<Vec3>,
    /// The stand's entity, where the machine has one.
    stand: Option<Entity>,
    /// The camera is to frame the machine anew: a new machine, or a view preset was picked.
    fit: bool,
    /// The views the user saved, of all machines.
    views: Vec<SavedView>,
    /// The user has moved the camera since it last framed the machine: a resized view leaves it where it is.
    moved: bool,
    overlays: ui::Overlays,
    /// The graphics card can trace rays (`live`).
    can_trace: bool,
    /// Which parts are drawn, and the measuring tool while it is taken with what it reads.
    shown: shown::Shown,
    exploded: Option<(Vec3, Vec3)>,
    measure: Option<measure::Measure>,
    reading: Option<measure::Reading>,
    /// The quality is the one the last run left: no weak graphics card lowers it (`stage::suit_card`).
    quality_picked: bool,
    adaptive: frames::Adaptive,
    /// The end of an axis being pulled in the view (`Model::stroke_handles`) and the stroke it has there, m.
    pull: Option<(sim_app::model::Handle, f64)>,
    /// The tabs shown and the check picked.
    panels: ui::PanelState,
    /// The panels' look is set: once, on the first frame.
    themed: bool,
    /// Where the drawn parts were told to find their CAD meshes (`MeshSource`): another, and they are drawn anew.
    meshes: MeshSource,
    mesh_version: Option<(u64, bool)>,
    /// The user's folder of makers' CAD files, kept in the settings.
    cad_folder: Option<String>,
    cad_files: cad_files::Files,
    /// The 3D view's rectangle in logical pixels: (left, top, right, bottom).
    view_rect: [f32; 4],
    frame: u32,
    /// Where the screenshot hook scrolls the right panel to, in pixels from its top.
    scroll: Option<f32>,
    /// The scenes over the scopes' window, for the timeline to scrub and replay (`replay::record`); the newest few, which
    /// the live view draws between, and the moment it has come to; and what the view draws this frame (`picture`).
    recorded: Scenes,
    live: Scenes,
    pace: replay::Pace,
    now: f64,
    drawn: Scene,
    /// How far each part was turned about its own axis in the last picture, by its id and how many of that id came before.
    turned: std::collections::HashMap<(&'static str, usize), f64>,
    timeline: ui::Timeline,
    /// Whether the simulation was paused when the timeline left the newest scene, to be so again when it returns.
    was_paused: bool,
    /// The travelled path's points with their speed and plan (`session::ViewNews`), as the model's `trail` has them.
    trail_points: Vec<TrailPoint>,
    /// Its line in the view.
    trail: trail::Trail,
    /// The machine tells a mode to show, and whether the session was last asked to show it.
    has_mode: bool,
    /// The drawn parts are the recorded line's (`line::Recorded`), not the machine's.
    line_drawn: bool,
    /// The CAD file drawn in place of the machine, and which of its axes is up: another, and the view is framed anew.
    cad_drawn: Option<(std::time::Instant, usize)>,
    mode_sent: bool,
    phase_sent: Option<f64>,
    /// What the compare switch picks, and the run with it otherwise while compared (`ghost`), drawn by `ghost_parts`: by the
    /// part's id and place among those of that id (`occurrence`), each with what its solid was made of.
    compared: Option<Other>,
    ghost: Option<Ghost>,
    /// That run on its way (`start_ghost`).
    ghost_job: Option<Job<Ghost>>,
    ghost_parts: std::collections::HashMap<(&'static str, usize), (Entity, Drawn)>,
    /// The view's recording, while the Record button is on, and the videos still being made from stopped ones.
    recording: Option<video::Recording>,
    encodings: Vec<video::Encoding>,
    /// The dialog for a picture or film of the view, and the one being made.
    shooting: shoot::Shooting,
    /// What the plot pictures saved say, from the screenshot's observer, for the messages.
    notes: std::sync::Arc<std::sync::Mutex<Vec<Message>>>,
    /// What floats over the 3D view this frame: its controls, the timeline and the tool view.
    covered: Vec<egui::Rect>,
    /// A picture is being made of the view, which shows it meanwhile (`shoot`).
    posed: Option<shoot::Posed>,
    /// What waits for the answer to the question about unsaved edits.
    ask: Option<Ask>,
    /// The folders the app writes to, and the drafts and logs of runs that crashed.
    desk: desk::Desk,
    /// The plots' own window and what was asked for there.
    plots: plots_window::Plots,
}

impl State {
    /// The scene whose values are written over the view: the one drawn, or in a film's picture, which is of many moments,
    /// the one of its middle.
    fn said(&self) -> &Scene {
        self.posed.as_ref().and_then(|p| p.said.as_ref()).unwrap_or(&self.drawn)
    }
}

/// What would drop the config's edits and so asks first.
#[derive(Clone)]
enum Ask {
    Machine(&'static sim_core::MachineEntry),
    /// A config or machine file to open, named when the question is asked: the file field changes with a save.
    Open(String),
    /// The machine of the "New machine" dialog, made when the question is answered.
    New,
    /// A proposal of the design search or a variant of the project, opened as the machine shown.
    Proposal(TakeOver),
    Close,
}

/// The ghost's colour: a light neutral grey, see-through, none of the palette's meaning colours.
const GHOST: Color = Color::srgba(0.86, 0.88, 0.92, 0.25);

/// How far back the ghost is drawn (`StandardMaterial::depth_bias`), about a millimetre from a few metres away: where
/// the two runs stand in the same place the machine is seen, not a flicker of both.
const GHOST_BEHIND: f32 = -3000.0;

/// Where the camera looks from at the start: over the machine's left shoulder and a little down on it.
const START_YAW: f32 = 0.5;
const START_PITCH: f32 = 0.3;

/// The view's height in logical pixels the camera leaves free of the machine at the top and at the bottom when it
/// frames it (`orbit::frame`): the folded controls' row on top is some 36 pixels tall, the timeline below with the
/// cycle's bars some 95, and both are 10 from the edge. Framed in the whole height, a tall machine (the six-axis arm) had its top under the controls and
/// its base under the timeline.
const OVERLAY_ROOM: [f32; 2] = [56.0, 112.0];

/// The planned path's line (`draw_paths`): wider than the travelled one and a little behind it, so that both show
/// where the tool follows the plan. Drawn as the other lines, at the same depth the travelled line lost the depth
/// test to the plan's drawn before it and was never seen.
#[derive(Default, Reflect, GizmoConfigGroup)]
struct PlanLine;

/// Dark edging separates the actual path from metal and the planned line.
/// It remains depth tested so that solid parts still occlude the path.
#[derive(Default, Reflect, GizmoConfigGroup)]
struct TrailEdge;
const TRAIL_EDGE: Color = Color::srgb(0.035, 0.07, 0.11);

/// How far behind the plan's line is drawn: its depth times 1 less this, a hair, so that it hides nothing else.
const PLAN_BEHIND: f32 = 1e-3;

/// The gap between the tool and the plan, as the plan overlay and the deviation tube draw it.
const GAP: Color = Color::srgb(0.9, 0.3, 0.9);

/// The axes' travel limits (`Overlays::travel`): a light steel blue, none of the palette's meaning colours.
const TRAVEL: Color = Color::srgb(0.62, 0.72, 0.95);

/// Where the tool view's camera stands from the tool: in front, a little above, a quarter of a metre away.
const TOOL_VIEW_FROM: Vec3 = Vec3::new(0.0, 0.07, 0.24);
/// The tool view's size in the window, in logical pixels; its picture is rendered at twice that, to stay sharp on
/// screens that scale.
const TOOL_VIEW_SIZE: egui::Vec2 = egui::vec2(260.0, 180.0);

/// The picture the 3D view's camera renders into, as large as the view (`stage::fit_picture`), and its id in the panels.
/// Not the window itself, of which the view is only a part: Bevy's smoothing of the edges and its other passes over the
/// picture take it for the whole.
#[derive(Resource)]
struct ViewPicture(egui::TextureId);

/// The picture the tool view's camera renders into, and its id in the panels.
#[derive(Resource)]
struct ToolView(egui::TextureId);

#[derive(Component)]
struct ToolCamera;

/// The unit box, stretched to an obstacle.
#[derive(Resource)]
struct Shapes {
    cube: Handle<Mesh>,
}

#[derive(Component)]
struct WorldCamera;

/// The coloured path's lines (`Model::path_colours`): wider than the other lines, so that their colour reads.
#[derive(Default, Reflect, GizmoConfigGroup)]
struct PathGizmos;

fn main() -> AppExit {
    // First of all: everything below may have something to say.
    terminal::attach();
    sim_components::provenance::built_from(sim_build::COMMIT, sim_build::MODIFIED);
    let env = |name: &str| std::env::var(name).ok();
    // What the last run left (`settings`): under the values the environment and the arguments give.
    let settings_file = settings::path(env);
    let (stored, note) = settings_file.as_deref().map(settings::load).unwrap_or_default();
    let simple = stored.starts_simple(settings_file.as_deref().is_some_and(std::path::Path::exists));
    let lang = settings::language(
        LANGUAGES,
        env("SIM_APP_LANG").as_deref(),
        stored.lang.as_deref(),
        settings::system_language(env).as_deref(),
    );
    sim_app::threads::share();
    let texts = sim_app::model::texts(lang, MACHINES[0]);
    if std::env::args().skip(1).any(|arg| matches!(arg.as_str(), "--help" | "-h")) {
        println!("{}", terminal::help(&texts));
        return AppExit::Success;
    }
    if std::env::args().skip(1).any(|arg| arg == "--version") {
        println!("{}", desk::version());
        return AppExit::Success;
    }
    // Beside the settings, so that a test or the screenshot hook, which have none, leaves the user's alone.
    let own = settings_file.as_deref().and_then(std::path::Path::parent).map(std::path::Path::to_path_buf);
    if let Some(own) = &own {
        let title = texts.tr("ui-window-title").to_string();
        let (start, later) = (texts.tr("ui-crash-start").to_string(), texts.tr("ui-crash-window").to_string());
        crash::watch(desk::logs(own), desk::version(), move |log, said| {
            let what = if terminal::starting() { &start } else { &later };
            terminal::tell(&title, &format!("{what}\n\n{said}\n\n{log}"));
        });
    }
    let settings_file = settings_file.map(|path| settings_file_of(path, &stored, note.as_ref()));
    let args: Vec<String> = std::env::args().collect();
    let refuse = |(key, detail): Message| {
        terminal::tell(texts.tr("ui-window-title"), &texts.tr_arg(key, &detail));
        std::process::exit(2)
    };
    // `sim-app --catalog DIR`: the catalogue from a directory instead of the compiled-in one, `--catalog-extra DIR` the
    // company's own parts over it. Before a machine file is opened, which may name parts.
    let folder = |option: &str| args.windows(2).find(|w| w[0] == option).map(|w| std::path::Path::new(&w[1]));
    if let (dir, own) = (folder("--catalog"), folder("--catalog-extra"))
        && (dir.is_some() || own.is_some())
        && let Err(e) = sim_components::catalog::use_directories(dir, own)
    {
        refuse((e.key(), e.detail().to_string()));
    }
    // `sim-app --machine-file FILE` starts with a machine defined in a file (docs/machine-files.md); without it, the
    // file or machine of the last run.
    let file = args.windows(2).find(|w| w[0] == "--machine-file").map(|w| w[1].clone());
    // `sim-app --set path=value`, repeatable: any config value by its dotted path, as `sim-cli --set` takes it.
    let sets: Vec<String> = args.windows(2).filter(|w| w[0] == "--set").map(|w| w[1].clone()).collect();
    if let Some(done) = shoot_as_told(&args, file.as_deref(), &sets, &stored, lang) {
        match done {
            Ok(said) => said.iter().for_each(|(key, detail)| println!("{}", texts.tr_arg(key, detail))),
            Err((key, detail)) => {
                eprintln!("{}", texts.tr_arg(key, &detail));
                std::process::exit(2);
            }
        }
        return AppExit::Success;
    }
    // The names given above are from where the app was started; those typed in the window are from the user's folder.
    let file = file.map(|file| std::path::absolute(&file).map_or(file, |path| path.display().to_string()));
    if own.is_some() {
        places::leave_program(stored.folder.as_deref());
    }
    let as_left = |stored: &Settings, model: &mut Model| {
        let on = |unit: Option<bool>| unit.unwrap_or(false);
        model.math.formulas = stored.formulas.clone().unwrap_or_default();
        model.units = Units { rpm: on(stored.rpm), mm: on(stored.mm), comma: on(stored.comma) };
        model.set_speed(stored.speed.unwrap_or(1.0).clamp(*ui::SPEEDS.start(), *ui::SPEEDS.end()));
    };
    let patience = if sets.is_empty() { START_WAIT } else { std::time::Duration::MAX };
    let left = stored.clone();
    // The machine is built while Bevy starts.
    let first = Job::spawn(move |_| {
        let mut model = match file {
            Some(file) => Model::of_start_file(&file, lang),
            None => restore(&left, lang),
        };
        model.messages.splice(0..0, note);
        as_left(&left, &mut model);
        model.set_at_start(&sets)?;
        if simple {
            model.show_simple(true);
        }
        Ok(model)
    });
    // SIM_APP_SIZE ("1280x720"): another window size, for the screenshot hook (`developer_hooks`).
    let size = std::env::var("SIM_APP_SIZE").ok().and_then(|s| {
        let (w, h) = s.split_once('x')?;
        Some((w.parse().ok()?, h.parse().ok()?))
    });
    let window = Window {
        title: texts.tr("ui-window-title").into(),
        resolution: size.unwrap_or((1600u32, 900u32)).into(),
        ..default()
    };
    let mut app = App::new();
    // The close request is answered by `on_close_request`, which asks first where edits would be lost.
    app.add_plugins(
        DefaultPlugins
            .set(WindowPlugin { primary_window: Some(window), close_when_requested: false, ..default() })
            .set(RenderPlugin { render_creation: stage::card().into(), ..default() })
            .set(frames::workers()),
    );
    // From here on nothing long is done on this thread, the window's.
    set_window(Mark::Yes);
    let model = match first.wait(patience) {
        Some(Ok(model)) => model,
        Some(Err(message)) => refuse(message),
        // A file on a share that does not answer: the window opens with the first machine, and shows the other once it
        // is there.
        None => {
            let mut model = Model::new(MACHINES[0], lang);
            as_left(&stored, &mut model);
            model.open_later(first);
            model
        }
    };
    add_app(&mut app, model);
    frames::go_first(&mut app);
    space_mouse::listen();
    app.add_plugins(RenderDiagnosticsPlugin).add_systems(Update, stage::warm.after(SceneSystems));
    if let Some(file) = settings_file {
        app.insert_resource(file);
    }
    let look = ui::simple::Look {
        hint: (!stored.hints_seen.unwrap_or(false)).then_some(0),
        price: stored.kwh_price,
        hours: stored.hours_per_year,
        ..default()
    };
    let mut state = app.world_mut().resource_mut::<State>();
    state.panels = ui::PanelState {
        light: stored.light.unwrap_or(false),
        distinct: stored.distinct.unwrap_or(false),
        text: stored.text_size.map(|size| size as f32),
        sound: stored.sound.unwrap_or(false),
        loud: stored.volume.map(|volume| volume as f32),
        smooth_video: stored.smooth_video.unwrap_or(false),
        simple,
        look,
        ..default()
    };
    state.desk.set_folder(stored.folder);
    state.shooting.chosen = stored.ffmpeg;
    state.views = stored.views.unwrap_or_default();
    if let Some(own) = own {
        let said = state.desk.start(&own);
        state.model.messages.extend(said);
    }
    let quality = stored.quality.as_deref().and_then(Quality::from_id);
    (state.overlays.quality, state.quality_picked) = (quality.unwrap_or_default(), quality.is_some());
    state.overlays.controls = stored.view_controls.unwrap_or(false);
    state.overlays.adaptive = stored.adaptive.unwrap_or(false);
    state.overlays.blur = stored.motion_blur.unwrap_or(false);
    state.overlays.steady = stored.steady_edges.unwrap_or(false);
    state.overlays.rays = stored.ray_tracing.unwrap_or(false);
    state.overlays.field = stored.field.as_deref().and_then(Field::from_id).unwrap_or_default();
    state.overlays.around = hall::Surroundings::named(stored.surroundings.as_deref().unwrap_or_default());
    state.cad_files.look_in(stored.cad_folder.as_deref());
    state.cad_folder = stored.cad_folder;
    app.world_mut().insert_non_send(sound::Device::default());
    // Not 0 where the graphics card was lost: the draft stays, and whoever started the app is told.
    app.run()
}

/// `sim-app --export-picture FILE` and `--export-video FILE`: makes them of the machine named, without a window, and ends;
/// `None` without either.
fn shoot_as_told(
    args: &[String],
    file: Option<&str>,
    sets: &[String],
    stored: &Settings,
    lang: &'static str,
) -> Option<Result<Vec<Message>, Message>> {
    let told = |option: &str| args.windows(2).find(|w| w[0] == option).map(|w| w[1].as_str());
    let given = |option: &str| args.iter().any(|arg| arg == option);
    let (picture, film) = (told("--export-picture"), told("--export-video"));
    if !given("--export-picture") && !given("--export-video") {
        return None;
    }
    let make = || {
        let path = std::path::PathBuf::from(picture.or(film).ok_or(("ui-shoot-no-file", String::new()))?);
        let number = |option: &'static str, usual: f64| match told(option) {
            Some(text) => {
                let number = text.parse::<f64>().ok().filter(|n| n.is_finite());
                number.ok_or(("ui-shoot-unread", format!("{option} {text}")))
            }
            None if given(option) => Err(("ui-shoot-unread", option.to_string())),
            None => Ok(usual),
        };
        let pair = |option: &'static str, by: char, usual: [f64; 2]| match told(option) {
            Some(text) => {
                let two = text.split_once(by).and_then(|(a, b)| Some([a.trim().parse().ok()?, b.trim().parse().ok()?]));
                two.filter(|two: &[f64; 2]| two.iter().all(|n| n.is_finite()))
                    .ok_or(("ui-shoot-unread", format!("{option} {text}")))
            }
            None => Ok(usual),
        };
        let mut model = match (file, told("--machine")) {
            (Some(file), _) => Model::of_start_file(file, lang),
            (None, Some(id)) => {
                Model::new(sim_machines::find(id).ok_or(("ui-shoot-no-machine", id.to_string()))?, lang)
            }
            (None, None) => return Err(("ui-shoot-which", String::new())),
        };
        // A file that cannot be read leaves the first machine there, which nobody asked for.
        if file.is_some() && model.file.is_empty() {
            return Err(model.messages.pop().unwrap_or(("ui-shoot-which", String::new())));
        }
        model.set_at_start(sets)?;
        let mut form = shoot::Form::default();
        let ending = path.extension().and_then(|e| e.to_str()).unwrap_or_default().to_ascii_lowercase();
        form.kind = match (picture, given("--traced")) {
            (Some(_), true) => shoot::Kind::Traced,
            (Some(_), false) => shoot::Kind::Picture,
            (None, _) => shoot::Kind::Film,
        };
        if form.kind == shoot::Kind::Film {
            let endings = [shoot::Ending::Mp4, shoot::Ending::Webm, shoot::Ending::Png];
            let known = endings.into_iter().find(|e| e.id() == ending);
            form.ending = known.ok_or(("ui-film-ending", path.display().to_string()))?;
        }
        let at = number("--at", 0.0)?;
        form.size = pair("--size", 'x', form.size.map(f64::from))?.map(|s| s as u32);
        (form.marks, form.clear) = (!given("--no-marks"), given("--transparent"));
        form.lens = given("--depth-of-field");
        form.timing.start = at;
        form.timing.length = number("--seconds", model.performance_s().unwrap_or(form.timing.length))?;
        form.timing.speed = number("--speed", 1.0)?;
        form.timing.fps = number("--fps", 60.0)? as u32;
        let samples = number("--samples", 0.0)? as usize;
        if samples > 0 {
            (form.timing.samples, form.paths) = (samples, samples as u32);
        }
        let [yaw, pitch] = pair("--view", ',', [START_YAW, START_PITCH].map(|v| f64::from(v.to_degrees())))?;
        let turned = ((yaw as f32).to_radians(), (pitch as f32).to_radians());
        let look = shoot::Look::plain(&model, turned, Quality::High);
        let ffmpeg = sim_app::film::find_ffmpeg(stored.ffmpeg.as_deref());
        let order = form.order(look, at, path, ffmpeg);
        // Made on a thread of its own, as from the window; how far it is goes to the terminal.
        let mut shooting = shoot::Shooting::default();
        shooting.start(order);
        let mut said = Vec::new();
        while said.is_empty() {
            said = shooting.poll(std::time::Duration::from_secs(1));
            if let Some((done, total)) = shooting.progress().filter(|(_, total)| *total > 0) {
                eprintln!("{} %", 100 * done / total);
            }
        }
        if said[0].0 == "ui-shoot-saved" { Ok(said) } else { Err(said.remove(0)) }
    };
    Some(make())
}

/// How long the window waits, before it opens, for the machine of the last run.
const START_WAIT: std::time::Duration = std::time::Duration::from_secs(1);

/// Where the settings are kept: only the real app has it, so that a test or a hook never writes the user's file.
#[derive(Resource)]
struct SettingsFile {
    path: std::path::PathBuf,
    /// The file could not be read at the start: it is the user's, so it is not written over.
    keep: bool,
    /// The config file the settings name that was not there at the start, until the user picks another machine or file.
    missing: Option<String>,
}

/// The settings file at `path` as `main` keeps it, with what `settings::load` read from it: a file that could not be
/// read, or is of another version (`note`), stays as it is, and a remembered config file that is only missing now (an
/// offline share) stays remembered.
fn settings_file_of(path: std::path::PathBuf, stored: &Settings, note: Option<&Message>) -> SettingsFile {
    let missing = stored.config_file.clone().filter(|f| !std::path::Path::new(f).is_file());
    SettingsFile { path, keep: note.is_some(), missing }
}

/// The file or machine the last run ended with, as the settings have it; for a file that is gone, which is said, the
/// first machine.
fn restore(stored: &Settings, lang: &'static str) -> Model {
    match (&stored.config_file, stored.machine.as_deref().and_then(sim_machines::find)) {
        (Some(file), _) if !std::path::Path::new(file).is_file() => {
            let mut model = Model::new(MACHINES[0], lang);
            model.messages.push(("ui-settings-file-missing", file.clone()));
            model
        }
        (Some(file), _) => {
            let mut model = Model::of_start_file(file, lang);
            // Said at every start, it would only be in the way; a refusal stays.
            model.messages.retain(|(key, _)| !matches!(*key, "ui-config-opened" | "ui-machine-file-opened"));
            model
        }
        (None, entry) => Model::new(entry.unwrap_or(MACHINES[0]), lang),
    }
}

/// The views saved of the machine shown, oldest first: the keys 1 to 9 show them in this order.
fn views_of<'a>(views: &'a [SavedView], machine: &str) -> impl Iterator<Item = &'a SavedView> {
    views.iter().filter(move |v| v.machine == machine)
}

/// Keeps where the camera is to be, by this name or by the next free number; a view of that name is replaced.
fn save_view(state: &mut State, name: String) {
    let name = name.trim();
    let taken = |name: &str| views_of(&state.views, state.model.entry.id).any(|v| v.name == name);
    let numbered = |n: usize| state.model.tr.tr_arg("ui-view-saved-number", &n.to_string());
    let name = if name.is_empty() { (1..).map(numbered).find(|n| !taken(n)).unwrap() } else { name.to_string() };
    let Orbit { yaw, pitch, distance, target } = state.orbit;
    let view = SavedView {
        name,
        machine: state.model.entry.id.to_string(),
        yaw: yaw.into(),
        pitch: pitch.into(),
        distance: distance.into(),
        target: target.to_array().map(f64::from),
        parallel: state.overlays.ortho,
    };
    match state.views.iter_mut().find(|v| v.name == view.name && v.machine == view.machine) {
        Some(old) => *old = view,
        None => state.views.push(view),
    }
}

/// What is saved of the window's state, when it changes (`save_settings`).
fn settings_of(state: &State) -> Settings {
    // What a lesson shows is not the user's.
    let model = state.model.own();
    Settings {
        lang: Some(state.model.lang.to_string()),
        light: Some(state.panels.light),
        quality: Some(state.overlays.quality.id().to_string()),
        adaptive: Some(state.overlays.adaptive),
        motion_blur: Some(state.overlays.blur),
        steady_edges: Some(state.overlays.steady),
        ray_tracing: Some(state.overlays.rays),
        field: Some(state.overlays.field.id().to_string()),
        surroundings: Some(state.overlays.around.names()),
        cad_folder: state.cad_folder.clone(),
        view_controls: Some(state.overlays.controls),
        rpm: Some(model.units.rpm),
        mm: Some(model.units.mm),
        comma: Some(model.units.comma),
        text_size: state.panels.text.map(|size| (size as f64 * 100.0).round() / 100.0),
        distinct: Some(state.panels.distinct),
        sound: Some(state.panels.sound),
        smooth_video: Some(state.panels.smooth_video),
        volume: state.panels.loud.map(|volume| (volume as f64 * 100.0).round() / 100.0),
        folder: state.desk.folder.clone(),
        ffmpeg: state.shooting.chosen.clone(),
        formulas: Some(model.math.formulas.clone()).filter(|list| !list.is_empty()),
        views: Some(state.views.clone()).filter(|list| !list.is_empty()),
        speed: Some(model.speed),
        // The file opened or saved to, not the field: a JSON machine file is reopened too, and a path typed but not
        // opened is none.
        config_file: Some(model.file.clone()),
        machine: Some(model.entry.id.to_string()),
        simple: Some(state.panels.simple),
        hints_seen: Some(state.panels.look.hint.is_none()),
        kwh_price: state.panels.look.price,
        hours_per_year: state.panels.look.hours,
    }
}

/// Writes the settings once they have stood still for a moment (a slider drag changes them every frame), and at the
/// app's exit. A file that cannot be written is said once, and tried again at the next change.
fn save_settings(
    file: Option<ResMut<SettingsFile>>,
    mut state: ResMut<State>,
    mut exits: MessageReader<AppExit>,
    mut seen: Local<(Option<Settings>, Option<Settings>, u32)>,
) {
    let exiting = exits.read().count() > 0;
    let Some(mut file) = file.filter(|f| !f.keep) else { return };
    // What is shown until another machine is there is not what the user is working on.
    if state.model.opening().is_some() {
        return;
    }
    let mut now = settings_of(&state);
    // With the file missing, `restore` showed the default machine and no file; another machine or file is the user's
    // choice, and the missing file is forgotten for good.
    if now.config_file.as_deref() != Some("") || now.machine.as_deref() != Some(MACHINES[0].id) {
        file.missing = None;
    }
    if now.config_file.as_deref() == Some("") {
        now.config_file = file.missing.clone().or(now.config_file);
    }
    let (written, last, still) = &mut *seen;
    if last.as_ref() != Some(&now) {
        (*last, *still) = (Some(now.clone()), 0);
    }
    *still += 1;
    if written.as_ref() == Some(&now) || (*still < 20 && !exiting) {
        return;
    }
    *written = Some(now.clone());
    if let Err(message) = settings::save(&file.path, &now) {
        state.model.messages.push(message);
    }
}

/// The app's state, panels and systems, on top of Bevy's plugins (`main`'s, or the window tests' without a screen).
fn add_app(app: &mut App, model: Model) {
    // The window idles while nothing moves (`update_mode`); in the real app the winit plugin finds this one and keeps it.
    app.insert_resource(ClearColor(stage::backdrop(false)))
        .insert_resource(WinitSettings::game())
        .insert_resource(State {
            model,
            orbit: Orbit { yaw: START_YAW, pitch: START_PITCH, distance: 2.5, target: Vec3::ZERO },
            seen: None,
            parts: Vec::new(),
            floor: None,
            bounds: None,
            outline: Vec::new(),
            stand: None,
            fit: false,
            views: Vec::new(),
            moved: false,
            overlays: ui::Overlays::default(),
            can_trace: false,
            shown: Default::default(),
            exploded: None,
            measure: None,
            reading: None,
            quality_picked: false,
            adaptive: Default::default(),
            pull: None,
            panels: ui::PanelState::default(),
            themed: false,
            meshes: MeshSource::default(),
            mesh_version: None,
            cad_folder: None,
            cad_files: Default::default(),
            part_ids: Vec::new(),
            tints: Vec::new(),
            view_rect: [0.0; 4],
            frame: 0,
            scroll: None,
            recorded: Scenes::new(),
            live: Scenes::new(),
            pace: replay::Pace::default(),
            now: 0.0,
            drawn: Scene::default(),
            turned: std::collections::HashMap::new(),
            timeline: ui::Timeline::default(),
            was_paused: false,
            trail_points: Vec::new(),
            trail: Default::default(),
            has_mode: false,
            line_drawn: false,
            cad_drawn: None,
            mode_sent: false,
            phase_sent: None,
            compared: None,
            ghost: None,
            ghost_job: None,
            ghost_parts: Default::default(),
            recording: None,
            encodings: Vec::new(),
            shooting: Default::default(),
            notes: Default::default(),
            covered: Vec::new(),
            posed: None,
            ask: None,
            desk: desk::Desk::default(),
            plots: plots_window::Plots::default(),
        })
        .add_plugins(EguiPlugin::default())
        .init_gizmo_group::<PathGizmos>()
        .init_gizmo_group::<PlanLine>()
        .init_gizmo_group::<TrailEdge>()
        .init_gizmo_group::<measure::OnTop>()
        .init_resource::<Solids>()
        .init_resource::<cad_view::Dressed>()
        .init_resource::<thin::Seen>()
        .add_plugins((stage::add, section::add, live::Rays))
        .add_systems(Startup, (setup, stage::suit_card))
        .add_systems(First, look::mend_shaders.run_if(resource_exists::<Assets<Shader>>))
        .add_systems(
            Update,
            (
                (
                    follow_opened,
                    cad_files::watch,
                    sync_scene,
                    belt::sync_belts,
                    lines::sync_lines,
                    fill_obstacles,
                    sync_ghost,
                    paint_cad_parts.run_if(any_with_component::<CadPart>),
                    marks::draw_arrows,
                )
                    .chain(),
                marks::draw_ability,
                (cad_view::draw_links, cad_view::draw_solids, reach_view::draw).chain(),
                (hall::build, hall::open_up).chain(),
                (shown::hide_parts, section::cut_parts, live::trace, measure::read, measure::draw).chain(),
                (draw_paths, trail::draw, trail::draw_run, trail::look).chain(),
                orbit_camera,
                camera_projection,
                (
                    stage::focus,
                    stage::light_stage,
                    stage::light_rooms,
                    stage::fit_picture,
                    stage::sort_glass,
                    stage::follow_mirror,
                    thin::see,
                )
                    .chain(),
                follow_tool,
                sound::play,
                developer_hooks.run_if(|| std::env::var_os("SIM_APP_SCREENSHOT").is_some()),
                record,
                on_close_request,
                update_mode,
            )
                .chain()
                .in_set(SceneSystems),
        )
        // After the window is closed and the exit asked for, in the same frame: the runner exits right after it.
        .add_systems(Last, (finish_videos, save_settings, desk::keep).after(bevy::window::ExitSystems))
        .add_systems(PreUpdate, desk::paste.after(EguiPreUpdateSet::ProcessInput).before(EguiPreUpdateSet::BeginPass))
        .add_systems(EguiPrimaryContextPass, panels.run_if(|state: Res<State>| state.posed.is_none()));
    // All of it on the window's thread, whose mark (`set_window`) says that nothing long may be done there; on others'
    // the systems, each waiting for the one before, would gain nothing.
    app.edit_schedule(Update, single_threaded).edit_schedule(EguiPrimaryContextPass, single_threaded);
    frames::add(app);
    plots_window::add(app);
    access::add(app);
}

fn single_threaded(schedule: &mut Schedule) {
    schedule.set_executor(bevy::ecs::schedule::SingleThreadedExecutor::new());
}

/// The app's systems of `Update`: taking in what the simulation sent, and drawing it.
#[derive(SystemSet, Debug, Clone, PartialEq, Eq, Hash)]
struct SceneSystems;

fn setup(
    mut commands: Commands,
    mut gizmo_configs: ResMut<GizmoConfigStore>,
    mut egui_settings: ResMut<EguiGlobalSettings>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut images: ResMut<Assets<Image>>,
    mut egui_textures: ResMut<EguiUserTextures>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut floors: ResMut<Assets<stage::FloorMaterial>>,
) {
    stage::line_widths(&mut gizmo_configs, 1.0);
    // The panels get a camera of their own: the 3D view is a picture among them (`ViewPicture`).
    egui_settings.auto_create_primary_context = false;
    gizmo_configs.config_mut::<PlanLine>().0.depth_bias = PLAN_BEHIND;
    gizmo_configs.config_mut::<TrailEdge>().0.depth_bias = PLAN_BEHIND * 0.5;
    gizmo_configs.config_mut::<measure::OnTop>().0.depth_bias = -1.0;
    commands.insert_resource(Shapes { cube: meshes.add(Cuboid::new(1.0, 1.0, 1.0)) });
    commands.insert_resource(Textures::new(&mut images, &mut materials));
    // The studio the machine stands in: a room with softboxes for the metal to mirror (a plain sky gives metal nothing
    // to mirror, so it reads as grey plastic), filtered on the graphics card since it is made here and not shipped so.
    // What the main camera adds to it depends on the quality, and so do the lamps (`stage::light_stage`).
    let stage = Stage::new(&mut commands, &mut images, &mut meshes, &mut floors, &mut materials);
    // The tool view renders into a picture the panels show, not into the window: a camera with a viewport there
    // would clear or draw through the main view's picture under it. Only what the colours need is shared with the
    // main camera (HDR, the tone mapping, the sky light, the glow): without them the same parts look different.
    let mut picture = |size: egui::Vec2| {
        let (format, seen_as) = (TextureFormat::Rgba8Unorm, Some(TextureFormat::Rgba8UnormSrgb));
        let picture = images.add(Image::new_target_texture(size.x as u32, size.y as u32, format, seen_as));
        (picture.clone(), egui_textures.add_image(EguiTextureHandle::Strong(picture)))
    };
    let (view, id) = picture(egui::vec2(800.0, 600.0));
    commands.insert_resource(ViewPicture(id));
    let (picture, id) = picture((TOOL_VIEW_SIZE * 2.0).round());
    commands.insert_resource(ToolView(id));
    commands.spawn((
        ToolCamera,
        stage::aside(),
        Camera3d::default(),
        Camera { order: -3, is_active: false, ..default() },
        RenderTarget::Image(picture.into()),
        Transform::default(),
        Hdr,
        // Off for the occlusion, as the main camera's.
        Msaa::Off,
        Tonemapping::TonyMcMapface,
        Bloom::NATURAL,
    ));
    commands.spawn((
        WorldCamera,
        Camera3d::default(),
        // After the tool view's, which is as good before it: only two cameras of one order would be a riddle.
        Camera { order: -1, ..default() },
        RenderTarget::Image(view.into()),
        Transform::default(),
        Hdr,
        // Off for the occlusion, which needs it so: the edges are smoothed afterwards (`light_stage`).
        Msaa::Off,
        Tonemapping::TonyMcMapface,
    ));
    commands.insert_resource(stage);
    commands.spawn((PrimaryEguiContext, Camera2d, RenderLayers::none(), Msaa::Off));
}

/// Scene coordinates (x right, y into the depth, z up) to Bevy's (x right, y up, z towards the viewer).
fn to_bevy(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0] as f32, p[2] as f32, -p[1] as f32)
}

/// The turn whose x, y and z are these directions of the scene.
fn turn_of(axes: [[f64; 3]; 3]) -> Quat {
    Quat::from_mat3(&Mat3::from_cols(to_bevy(axes[0]), to_bevy(axes[1]), to_bevy(axes[2]))).normalize()
}

fn part_transform(part: &Part) -> Transform {
    let at = Transform::from_translation(to_bevy(part.pos));
    let ([x, y, z], back) = (part.axes(), |v: [f64; 3]| v.map(|c| -c));
    match &part.shape {
        Shape::Box { size } => at.with_rotation(turn_of([x, z, back(y)])).with_scale(Vec3::new(
            size[0] as f32,
            size[2] as f32,
            size[1] as f32,
        )),
        // A mesh of a turned or cut part stands along its y, its top where the scene has the part's front.
        Shape::Cylinder { radius, length } | Shape::Screw { radius, length, .. } => at
            .with_rotation(turn_of([x, back(y), back(z)]))
            .with_scale(Vec3::new(2.0 * *radius as f32, *length as f32, 2.0 * *radius as f32)),
        Shape::Prism { length, .. } => {
            at.with_rotation(turn_of([x, back(y), back(z)])).with_scale(Vec3::new(1.0, *length as f32, 1.0))
        }
        Shape::Segment { to, width } => {
            let ([along, across, through], length) = part.strip(*to);
            let middle = (at.translation + to_bevy(*to)) / 2.0;
            Transform::from_translation(middle)
                .with_rotation(turn_of([along, through, back(across)]))
                .with_scale(Vec3::new(length.max(1e-6) as f32, part.thickness(*width) as f32, *width as f32))
        }
    }
}

/// The least and the greatest corner of a part as it stands in the scene.
fn extent(part: &Part) -> (Vec3, Vec3) {
    if !matches!(part.shape, Shape::Segment { .. }) {
        let (at, half) = (part.pos, part.half_extent());
        let corner = |s: f64| to_bevy(std::array::from_fn(|i| at[i] + s * half[i]));
        return (corner(-1.0).min(corner(1.0)), corner(-1.0).max(corner(1.0)));
    }
    let t = part_transform(part);
    // Half the box along each axis: what its turned edges reach together.
    let (turned, half) = (Mat3::from_quat(t.rotation), t.scale.abs() / 2.0);
    let reach = turned.x_axis.abs() * half.x + turned.y_axis.abs() * half.y + turned.z_axis.abs() * half.z;
    (t.translation - reach, t.translation + reach)
}

/// The eight corners of a part's box, turned as the part is.
fn corners(part: &Part) -> [Vec3; 8] {
    if matches!(part.shape, Shape::Prism { .. }) {
        let (low, high) = extent(part);
        return std::array::from_fn(|i| Vec3::select(BVec3::new(i & 1 > 0, i >> 1 & 1 > 0, i >> 2 > 0), high, low));
    }
    box_corners(part_transform(part))
}

fn box_corners(t: Transform) -> [Vec3; 8] {
    std::array::from_fn(|i| t * (Vec3::new([-1.0, 1.0][i & 1], [-1.0, 1.0][(i >> 1) & 1], [-1.0, 1.0][i >> 2]) / 2.0))
}

/// A part drawn from a CAD file instead of its simple shape: the index of its part in the scene, and how the file lies in
/// it.
#[derive(Component)]
struct CadPart(usize, Transform);

/// The scene the 3D view draws this frame, once `sync_scene` has run: what stands in the machine's place, the timeline's
/// moment of what was recorded, or live the moment `Pace` has come to; a mode swings as it comes, at no simulated time.
fn picture(state: &State) -> Scene {
    if let Some(posed) = &state.posed {
        return posed.scene.clone();
    }
    if let Some(line) = state.model.views.line_scene() {
        return line;
    }
    let between = match state.timeline.time {
        Some(time) => replay::at(&state.recorded, time),
        None if state.mode_sent => None,
        None => replay::at(&state.live, state.now),
    };
    between.unwrap_or_else(|| state.model.scene.clone())
}

/// How many parts of the same id come before each part of `scene`, by which the load view tells them apart; nothing where
/// that view is off.
fn load_order(state: &State, scene: &Scene) -> Vec<usize> {
    let mut seen = std::collections::HashMap::new();
    let parts = if state.overlays.load { &scene.parts[..] } else { &[] };
    parts.iter().map(|p| occurrence(&mut seen, p.id).1).collect()
}

/// The colour of the `index`-th part of `scene` in the load view (`ui::load_color`), where that is switched on, with the
/// scene's `load_order`.
fn load_color(state: &State, scene: &Scene, order: &[usize], index: usize) -> Option<Color> {
    if state.model.views.machine_hidden() {
        return None;
    }
    if let Some(colour) = state.overlays.field.flat(&scene.parts[index], state.overlays.field_top) {
        return Some(colour);
    }
    ui::load_color(&state.model, scene.parts[index].id, *order.get(index)?).map(palette)
}

/// A CAD mesh's own material, kept while the part is painted in its scene colour.
#[derive(Component)]
struct VendorMaterial(Handle<StandardMaterial>);

/// Keeps the vendor's colours on a CAD part, except where it has none (`cad_files::watch`: the default material), while the heat, belt or load view colours it, or in x-ray: then the
/// part's own material paints it (see-through in x-ray, `sync_scene`). Runs every frame, since its meshes arrive some frames after the part is spawned.
fn paint_cad_parts(
    state: Res<State>,
    mut commands: Commands,
    cad_parts: Query<(Entity, &CadPart)>,
    children: Query<&Children>,
    mut meshes: Query<(AnyOf<(&mut MeshMaterial3d<StandardMaterial>, &mut section::Halved)>, Option<&VendorMaterial>)>,
) {
    let scene = &state.drawn;
    let order = load_order(&state, scene);
    for (root, CadPart(index, _)) in &cad_parts {
        let (Some(part), Some((_, ours))) = (scene.parts.get(*index), state.parts.get(*index)) else { continue };
        let coloured = part.heat.is_some()
            || part.highlight != 0.0
            || state.overlays.xray
            || state.model.lit(part.id)
            || load_color(&state, scene, &order, *index).is_some();
        for entity in children.iter_descendants(root) {
            // Cut by the section, its own material is kept aside.
            let Ok((of, vendor)) = meshes.get_mut(entity) else { continue };
            let mut material = match of {
                (Some(whole), _) => whole.map_unchanged(|m| &mut m.0),
                (_, Some(cut)) => cut.map_unchanged(|m| &mut m.0),
                _ => continue,
            };
            let own = vendor.map_or(&*material, |v| &v.0);
            let plain = *own == Handle::default();
            match (coloured || plain, vendor) {
                (true, None) => {
                    commands.entity(entity).insert(VendorMaterial(std::mem::replace(&mut *material, ours.clone())));
                }
                (true, Some(_)) if *material != *ours => *material = ours.clone(),
                (false, Some(VendorMaterial(own))) => {
                    *material = own.clone();
                    commands.entity(entity).remove::<VendorMaterial>();
                }
                _ => {}
            }
        }
    }
}

/// Belt stretch and warmth made visible (`model::part_color`).
fn part_color(part: &Part) -> Color {
    let [r, g, b] = sim_app::model::part_color(part.color, part.highlight, part.heat);
    Color::srgb(r, g, b)
}

/// A colour of the panels' palette in the 3D view, so that amber, cyan and red mean the same in both.
fn palette(color: egui::Color32) -> Color {
    Color::srgb_u8(color.r(), color.g(), color.b())
}

/// How long a force's arrow is drawn: growing with the force's order of magnitude, so that 10 N and 1000 N both
/// show (0.03 m and 0.2 m).
fn arrow_length(force: f32) -> f32 {
    0.1 * (1.0 + force / 10.0).log10()
}

/// In X-ray view mark actual samples through occluding parts, never drawing a
/// chord across a bend. Bound the work even on an hour-long recorded path.
fn xray_samples(points: &[TrailPoint], span: f32, top: &mut Gizmos<measure::OnTop>) {
    let radius = span * 0.003;
    let mut last: Option<Vec3> = None;
    for sample in points.iter().rev().step_by(points.len().div_ceil(512).max(1)) {
        let p = to_bevy(sample.at);
        if last.is_some_and(|q| p.distance_squared(q) < (radius * 5.).powi(2)) {
            continue;
        }
        for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
            top.line(p - radius * axis, p + radius * axis, palette(ui::measured()));
        }
        last = Some(p);
    }
}

/// The way of a cycle's last seconds in the 3D view (the paths that stay are `trail`'s); where they are
/// switched on, a grid on the floor and where the plan has the tool and had it (`marks` draws the force arrows); a box around the part
/// picked by a click; and the obstacles of the config with the clearance to the nearest.
fn draw_paths(
    state: Res<State>,
    mut gizmos: Gizmos,
    mut plan: Gizmos<PlanLine>,
    mut edge: Gizmos<TrailEdge>,
    mut top: Gizmos<measure::OnTop>,
) {
    mechanism::draw(&state, &mut top);
    if let Some((_, middle, width)) = state.floor {
        let flat = Isometry3d::new(middle, Quat::from_rotation_x(std::f32::consts::FRAC_PI_2));
        if state.overlays.grid {
            // The scale reference: cells of a round size, brighter, whose size the view writes (`panels`).
            let step = ui::nice_spacing(width);
            let cells = UVec2::splat((width / step).ceil() as u32);
            gizmos.grid(flat, cells, Vec2::splat(step), palette(ui::dim()).with_alpha(0.7));
        }
    }
    // The rest is the machine's, which a line shown hides.
    let line = state.model.views.machine_hidden();
    if state.overlays.travel && !line {
        for (_, line) in &state.model.session.travel {
            gizmos.linestrip(line.iter().map(|p| to_bevy(*p)), TRAVEL);
            for end in [line[0], line[line.len() - 1]] {
                gizmos.sphere(Isometry3d::from_translation(to_bevy(end)), 0.008, TRAVEL);
            }
        }
    }
    // The ends of the axes to pull their strokes by, and how far the one pulled goes.
    for handle in state.model.stroke_handles().into_iter().filter(|_| !line) {
        let pulled = state.pull.as_ref().filter(|(h, _)| h.axis == handle.axis).map(|p| p.1);
        let end = to_bevy(handle.end(pulled.unwrap_or(handle.stroke)));
        gizmos.line(to_bevy(handle.from), end, palette(ui::measured()));
        gizmos.sphere(Isometry3d::from_translation(end), 0.022, palette(ui::measured()));
    }
    let scene = &state.drawn;
    // The part's own box, a little larger so that it shows around it. A CAD part's box is the size the scene gives
    // it, which its mesh roughly fills.
    if let Some((id, nth)) = state.panels.part
        && let Some(part) = scene.parts.iter().filter(|p| p.id == id).nth(nth)
    {
        let mut around = part_transform(part);
        around.scale = around.scale.abs() * 1.06 + Vec3::splat(0.006);
        // Cyan, as the panels mark what is picked.
        gizmos.cube(around, palette(ui::measured()));
    }
    if state.overlays.planned
        && let (Some(tool), Some(planned)) = (scene.tool, scene.planned)
    {
        // The way from the tool to the plan, as many times longer as the deflections are drawn.
        let (tool, planned) = (to_bevy(tool), to_bevy(planned));
        let ghost = tool + (planned - tool) * state.model.exaggeration as f32;
        gizmos.line(tool, ghost, GAP);
        gizmos.sphere(Isometry3d::from_translation(ghost), 0.012, GAP);
    }
    // The obstacles' edges, over their translucent faces (`fill_obstacles`), red while a part touches one, and the
    // clearance to the nearest as a line (its value is a label, `panels`).
    for obstacle in scene.obstacles.iter().filter(|o| !o.away) {
        let (centre, size) = (to_bevy(obstacle.aabb.centre), to_bevy(obstacle.aabb.size).abs());
        let colour = palette(if obstacle.contact { ui::over_limit() } else { ui::dim() });
        gizmos.cube(Transform::from_translation(centre).with_scale(size), colour.with_alpha(0.6));
    }
    // The way round the obstacles that was found, before it is taken: the lines through its via points.
    if let Some(route) = &state.model.route {
        for line in &route.lines {
            gizmos.linestrip(line.iter().map(|p| to_bevy(*p)), palette(ui::measured()));
        }
    }
    // The cycle's targets while clicks add them: numbered by their order along the line, which closes on the first.
    if state.panels.place {
        let places: Vec<Vec3> = state.model.waypoint_places().into_iter().map(to_bevy).collect();
        gizmos.linestrip(places.iter().copied().chain(places.first().copied()), palette(ui::planned()));
        for (i, place) in places.iter().enumerate() {
            gizmos.sphere(
                Isometry3d::from_translation(*place),
                if i == 0 { 0.016 } else { 0.011 },
                palette(ui::planned()),
            );
        }
    }
    // The target of the segment open under the bars.
    if let Some(at) = state.panels.segment.and_then(|i| state.model.waypoint_places().get(i).copied()) {
        gizmos.sphere(Isometry3d::from_translation(to_bevy(at)), 0.02, palette(ui::chalk()));
    }
    if let Some((from, to, _)) = scene.clearance {
        gizmos.line(to_bevy(from), to_bevy(to), palette(ui::over_limit()));
    }
    // On the path that was run, coloured by what happened on it: its worst point red and the point read out there cyan.
    if let Some(colours) = state.model.path_colours() {
        gizmos.sphere(
            Isometry3d::from_translation(to_bevy(colours.points[colours.worst])),
            0.015,
            palette(ui::over_limit()),
        );
        if let Some(at) = state.model.inputs.path_probe.and_then(|i| colours.points.get(i)) {
            gizmos.sphere(Isometry3d::from_translation(to_bevy(*at)), 0.012, palette(ui::measured()));
        }
        // The coloured path is the travelled one, as its analysis ran it: the live trail would only cover it.
        return;
    }
    let mut through = |points: &[TrailPoint]| {
        if state.overlays.xray
            && !line
            && let Some((low, high)) = state.bounds
        {
            xray_samples(points, (high - low).length(), &mut top);
        }
    };
    if state.model.trail.is_none() {
        // No path is run: the tool's way of the last seconds, which fades towards its end.
        let recent = marks::recent(&state.recorded);
        let points = trail_until(&recent, Some(state.drawn.time));
        through(points);
        let by = Some(state.overlays.trail).filter(|by| *by == ui::TrailColor::Speed);
        let range = by.and_then(|by| trail_range(&recent, by)).map(|range| ui::trail_scale(state.overlays, range));
        let count = points.len().max(1) as f32;
        let opacity = |i: usize| (3. * i as f32 / count).min(1.);
        edge.linestrip_gradient(
            points.iter().enumerate().map(|(i, p)| (to_bevy(p.at), TRAIL_EDGE.with_alpha(opacity(i)))),
        );
        gizmos.linestrip_gradient(points.iter().enumerate().map(|(i, p)| {
            let color = range.map_or(palette(ui::measured()), |(low, high)| {
                let [r, g, b] = ui::trail_color(((p.speed - low) / (high - low).max(1e-12)) as f32);
                Color::srgb(r, g, b)
            });
            (to_bevy(p.at), color.with_alpha(opacity(i)))
        }));
        if state.overlays.planned {
            plan.linestrip(points.iter().map(|p| to_bevy(p.planned)), palette(ui::planned()).with_alpha(0.8));
        }
        return;
    }
    let points = trail_until(&state.trail_points, Some(state.drawn.time));
    through(points);
    // Scrubbed: the tool's error at that moment as an arrow from the path to the tool, as many times longer as the
    // deflections are drawn, so that its direction across or along the path shows.
    if let (Some(_), Some(p)) = (state.timeline.time, points.last()) {
        let (from, to) = (to_bevy(p.planned), to_bevy(p.at));
        if from.distance(to) > 0.0 {
            gizmos.arrow(from, from + (to - from) * state.model.exaggeration as f32, GAP);
        }
    }
}

/// The value a point of the travelled path is coloured by: the tool's speed in m/s, or its distance from the path the
/// plan drew in m (`Runner::trail_point`).
fn trail_value(p: &TrailPoint, by: ui::TrailColor) -> f64 {
    match by {
        ui::TrailColor::Speed => p.speed,
        _ => (0..3).map(|i| (p.at[i] - p.planned[i]).powi(2)).sum::<f64>().sqrt(),
    }
}

/// The lowest and highest value along the travelled path, for its colour scale.
fn trail_range(points: &[TrailPoint], by: ui::TrailColor) -> Option<(f64, f64)> {
    let values = points.iter().map(|p| trail_value(p, by));
    values.fold(None, |range, v| Some(range.map_or((v, v), |(low, high): (f64, f64)| (low.min(v), high.max(v)))))
}

fn inset_camera(tool: Vec3, view: u8) -> Transform {
    let (from, up) = match view {
        1 => (Vec3::Z, Vec3::Y),
        2 => (Vec3::X, Vec3::Y),
        3 => (Vec3::Y, Vec3::NEG_Z),
        _ => (TOOL_VIEW_FROM.normalize(), Vec3::Y),
    };
    Transform::from_translation(tool + from * TOOL_VIEW_FROM.length()).looking_at(tool, up)
}

/// The tool view's camera in front of the tool of the scene the view shows, looking at it; switched off with the
/// view, and where the scene has no tool.
fn follow_tool(state: Res<State>, camera: Single<(&mut Transform, &mut Camera), With<ToolCamera>>) {
    let (mut transform, mut camera) = camera.into_inner();
    let tool = state.drawn.tool.map(to_bevy);
    let on = state.overlays.tool_view && tool.is_some();
    if camera.is_active != on {
        camera.is_active = on;
    }
    if let Some(tool) = tool.filter(|_| on) {
        *transform = inset_camera(tool, state.overlays.inset_view);
    }
}

/// Whether what `action` starts would go with the machine shown, another being opened in its place: it is said and not
/// done, as an edit is, and not started on the next one either, which would move on its own some time after the click.
/// What stops the machine shown always does.
fn left_behind(model: &mut Model, action: &Action) -> bool {
    let left = model.machine_leaves() && action.starts();
    if left {
        model.say(("ui-opening-start", String::new()));
    }
    left
}

/// A command for the machine, and the same for the run compared beside it, so that both do the same.
fn command(state: &mut State, command: Command) {
    if let Some(ghost) = &mut state.ghost {
        ghost.command(command.clone());
    }
    state.model.command(command);
}

/// Another machine is there (`Model::opened`): the view follows.
fn follow_opened(mut state: ResMut<State>) {
    if let Some(path) = state.model.take_cad_built() {
        if state.model.dirty() {
            state.ask = Some(Ask::Open(path));
        } else {
            open_file(&mut state, &path);
        }
    }
    state.model.take_opened();
    show_opened(&mut state);
}

/// Takes in new samples, records the scene, and moves the drawn parts to where the scene the view shows says they are.
fn sync_scene(
    mut state: ResMut<State>,
    mut commands: Commands,
    stage: Res<Stage>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut transforms: Query<(&mut Transform, Option<&CadPart>, Option<&Drawn>), Without<WorldCamera>>,
    clock: Res<Time>,
    (bodies, seen_from, mut solids, mut meshes, textures, dressed): (
        Query<&Mesh3d>,
        Res<thin::Seen>,
        ResMut<Solids>,
        ResMut<Assets<Mesh>>,
        Res<Textures>,
        Res<cad_view::Dressed>,
    ),
) {
    let state = &mut *state;
    state.model.poll();
    let news = state.model.session.view_news();
    state.has_mode = news.has_mode;
    if news.restarted {
        state.trail_points.clear();
        // The machine took a path (the model sends it by itself when its plan arrives): the compared run takes it too.
        if let (Some(ghost), Some(run), false) = (&mut state.ghost, &state.model.path_run, news.trail.is_empty()) {
            ghost.command(run.command.clone());
        }
    }
    state.trail_points.extend(news.trail);
    state.trail_points.drain(..state.trail_points.len().saturating_sub(sim_app::session::TRAIL));
    let mode = state.overlays.mode && state.has_mode;
    let phase = state.overlays.mode_phase.filter(|_| mode);
    if phase != state.phase_sent {
        state.model.session.send(Request::ModePhase(phase));
        state.phase_sent = phase;
    }
    if mode != state.mode_sent {
        state.model.session.send(Request::Mode(mode));
        state.mode_sent = mode;
    }
    // A scene of the mode is of no moment of the run.
    for (time, scene) in std::mem::take(&mut state.model.arrived).into_iter().filter(|_| !mode) {
        replay::record(&mut state.recorded, time, &scene, state.model.window_s);
        replay::arrive(&mut state.live, time, scene);
    }
    if let Some((newest, _)) = state.live.back() {
        let speed = if state.model.paused { 0.0 } else { state.model.speed };
        state.now = state.pace.step(*newest, clock.delta_secs_f64(), speed);
    }
    let timeline = &mut state.timeline;
    if timeline.playing
        && let (Some(time), Some((end, _))) = (timeline.time, state.recorded.back())
    {
        // The replay stops at the newest scene, and stays there rather than going live, to be looked at again.
        let next = time + clock.delta_secs_f64() * timeline.speed;
        (timeline.time, timeline.playing) = (Some(next.min(*end)), next < *end);
    }
    if state.model.views.line_shown {
        state.model.views.recorded.iter_mut().for_each(|r| r.play(clock.delta_secs_f64()));
    }
    if state.model.views.line_shown != state.line_drawn {
        // The machine or the line in its place: drawn and framed anew.
        state.line_drawn = !state.line_drawn;
        state.part_ids.clear();
        state.panels.part = None;
    }
    let cad = state.model.views.cad.as_ref().filter(|_| state.model.views.cad_shown).map(|w| (w.read, w.plan.up));
    if cad != state.cad_drawn {
        state.cad_drawn = cad;
        state.part_ids.clear();
        state.panels.part = None;
    }
    state.drawn = picture(state);
    state.exploded = state
        .overlays
        .explode
        .filter(|_| state.measure.is_none() && !state.model.views.machine_hidden())
        .and_then(|offset| offset.apply(&mut state.drawn.parts));
    if let (Some(section), Some(offset), Some(tool)) =
        (&mut state.overlays.section, state.overlays.section_offset, state.drawn.tool)
    {
        section.follow(tool, offset);
    }
    if state.overlays.field == Field::Settled {
        state.model.settle(&mut state.drawn);
    }
    let scene = &state.drawn;
    // Nothing is drawn before the panels have been laid out once: the camera is fitted to the view they leave.
    if state.view_rect[2] <= state.view_rect[0] {
        return;
    }
    // A recorded line may be of several configs, so its parts are drawn as boxes, not as the machine's CAD meshes.
    let line = state.model.views.machine_hidden();
    let version = (state.model.config.version(), line);
    let same_library = match (&state.meshes.library, &state.cad_files.library) {
        (Some(a), Some(b)) => std::sync::Arc::ptr_eq(a, b),
        (None, None) => true,
        _ => false,
    };
    let refresh = state.mesh_version != Some(version)
        || state.meshes.read != state.cad_files.read
        || (!line && (state.meshes.file != state.model.file || !same_library));
    let source = refresh.then(|| {
        let source =
            if line { MeshSource::default() } else { MeshSource::with(&state.model, state.cad_files.library.as_ref()) };
        MeshSource { read: state.cad_files.read, ..source }
    });
    state.mesh_version = Some(version);
    let same_source = source.as_ref().is_none_or(|s| s == &state.meshes);
    if !same_source || scene.parts.iter().map(|p| p.id).ne(state.part_ids.iter().copied()) {
        let ids: Vec<_> = scene.parts.iter().map(|p| p.id).collect();
        let mut counts = std::collections::HashMap::new();
        for &id in &ids {
            *counts.entry(id).or_insert(0usize) += 1;
        }
        // The parts changed order, or one came or went (the payload), or it is another machine or config file.
        // The drawn parts stay, matched again by id and by how many of that id came before (the second
        // "post"): the belt reorders its parts nearly every frame, and a CAD mesh spawned anew takes frames to
        // load. Another config file may bring other CAD meshes, so then everything is drawn anew.
        // Drawn parts that were forgotten (`part_ids` cleared for a new machine or config) are drawn anew too.
        let same_config = same_source && state.part_ids.len() == state.parts.len();
        let anew = !same_config || state.parts.is_empty();
        let mut kept = std::collections::HashMap::new();
        let mut seen = std::collections::HashMap::new();
        for (old_index, (entity, material)) in state.parts.drain(..).enumerate() {
            if same_config {
                kept.insert(occurrence(&mut seen, state.part_ids[old_index]), (entity, material));
            } else {
                commands.entity(entity).despawn();
            }
        }
        if let Some(source) = source {
            state.meshes = source;
        }
        seen.clear();
        for (index, part) in scene.parts.iter().enumerate() {
            let (id, nth) = occurrence(&mut seen, part.id);
            if let Some((entity, material)) = kept.remove(&(id, nth)) {
                if let Ok((_, Some(cad), _)) = transforms.get(entity) {
                    commands.entity(entity).insert(CadPart(index, cad.1));
                }
                state.parts.push((entity, material));
                continue;
            }
            // Its simple shape until the file is read, and where it cannot be.
            let count = counts[part.id];
            if let Some(mut found) = state.meshes.found(part.id, nth, count)
                && let Some(world) = state.cad_files.take(&found.file)
                && let Some(lies) = found
                    .named
                    .as_ref()
                    .map_or(Some(found.place), |named| state.cad_files.lie(&found.file, named, part))
            {
                found.place = lies;
                let at = part_transform(part).with_scale(Vec3::ONE) * found.place;
                let entity = commands.spawn((WorldAssetRoot(world), at, CadPart(index, found.place))).id();
                // The colour and finish are set by the move below, as the part is drawn.
                state.parts.push((entity, materials.add(StandardMaterial::default())));
                continue;
            }
            let made = look::size_of(part);
            let drawn = Drawn { design: look::design(part, &scene.parts), made };
            let mut entity = commands.spawn((look::place(part), Visibility::default()));
            // A strip of a belt or a line has no solid of its own to paint (`belt`, `lines`).
            let strip = matches!(drawn.design, Design::Belt | Design::Line);
            let material = if strip { default() } else { materials.add(StandardMaterial::default()) };
            solids.dress(&mut entity, drawn, part, &material, &mut meshes, &textures);
            let entity = entity.id();
            state.parts.push((entity, material));
        }
        for (entity, _) in kept.into_values() {
            commands.entity(entity).despawn();
        }
        if state.part_ids.is_empty() && !scene.parts.is_empty() {
            // First scene of a machine: the box its parts fill, for the camera to frame, and a floor under it.
            let wider = |(l, h): (Vec3, Vec3), c: Vec3| (l.min(c), h.max(c));
            let (low, high) =
                scene.parts.iter().flat_map(corners).fold((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)), wider);
            // The camera frames the parts wherever the axes take them (`Session::reach`): a lift that starts low rises
            // out of the start's box.
            let reach = if line { &Vec::new() } else { &state.model.session.reach };
            state.outline = scene.parts.iter().chain(reach).flat_map(corners).filter(|c| c.is_finite()).collect();
            let floor = stand::floor(&scene.parts, reach);
            // What the machine could reach below its own floor is not framed.
            state.outline.iter_mut().for_each(|p| p.y = p.y.max(floor));
            let (near, far) = state.outline.iter().copied().fold((low, high), wider);
            // A bare axis on its stand is higher over the floor than its lowest part.
            let near = near.with_y(near.y.min(floor));
            state.bounds = Some((near, far));
            state.orbit.target = (near + far) / 2.0;
            if let Some(old) = state.stand.take() {
                commands.entity(old).despawn();
            }
            let (beams, junctions) = if line {
                (Vec::new(), Vec::new())
            } else {
                (stand::beams(&scene.parts, reach, floor), stand::junctions(&scene.parts, reach, floor))
            };
            if !beams.is_empty() || !junctions.is_empty() {
                state.outline.extend(
                    beams.iter().flat_map(|(at, size)| box_corners(Transform::from_translation(*at).with_scale(*size))),
                );
                // Include the end boxes of the supply cables, including the
                // overhang of lids and feet, even in a three-quarter view.
                state.outline.extend(
                    junctions.iter().flat_map(|j| box_corners(j.place.with_scale(j.size + Vec3::new(0.04, 0., 0.008)))),
                );
                let (still, rooms) = stand::fixed(&scene.parts, reach).unwrap_or_default();
                let held: Vec<Part> = still.iter().map(|&i| scene.parts[i].clone()).collect();
                let mut whole = stand::whole(&beams, &held, &rooms, floor);
                whole.add(&stand::boxes(&junctions), Transform::IDENTITY);
                let bundle = (Mesh3d(meshes.add(whole.mesh())), MeshMaterial3d(stage.stand.clone()), marks::Annotation);
                state.stand = Some(commands.spawn(bundle).id());
            }
            (state.fit, state.seen) = (true, None);
            let section = &mut state.overlays.section;
            *section = section.map(|s| section::Section::through(state.bounds, s.axis));
            if let Some((old, ..)) = state.floor.take() {
                commands.entity(old).despawn();
            }
            // The floor lies under all the machine reaches, a hair lower so that a foot on it does not flicker.
            let width = (high - low).x.max((high - low).z) * 2.2 + 0.6;
            let middle = Vec3::new((low.x + high.x) / 2.0, near.y - 0.001, (low.z + high.z) / 2.0);
            state.floor = Some((commands.spawn(stage.floor(middle)).id(), middle, width));
        }
        if anew && !line {
            // What joins the machine's own frame, as pieces of its bars.
            let reach = &state.model.session.reach;
            let (still, rooms) = stand::fixed(&scene.parts, reach).filter(|_| !line).unwrap_or_default();
            for (i, pieces) in frame::joints(&scene.parts, &still, &rooms, state.floor.map_or(0.0, |f| f.1.y + 1e-3)) {
                let (entity, material) = &state.parts[i];
                if !transforms.get(*entity).is_ok_and(|(_, cad, _)| cad.is_some()) {
                    let back = Transform::from_matrix(look::place(&scene.parts[i]).to_matrix().inverse());
                    for (skin, solid) in pieces {
                        let mesh = Mesh3d(meshes.add(solid.moved(back).mesh()));
                        let own = if skin == Skin::Body { material.clone() } else { textures.skin(skin) };
                        commands.entity(*entity).with_child((look::Trim, mesh, MeshMaterial3d(own)));
                    }
                }
            }
        }
        state.part_ids = ids;
        // On to the move below: the parts kept were drawn where the last scene had them.
    }
    // The marks on parts that turn too fast to be followed from one picture to the next.
    let (mut seen, mut turned) = (std::collections::HashMap::new(), std::collections::HashMap::new());
    let mut fades: std::collections::HashMap<usize, f32> = std::collections::HashMap::new();
    let mut spins: std::collections::HashMap<usize, f64> = std::collections::HashMap::new();
    let turning = |p: &Part| matches!(p.shape, Shape::Cylinder { .. } | Shape::Screw { .. });
    let turning =
        scene.parts.iter().enumerate().filter(|(_, p)| p.id != "belt-tooth" && turning(p) || look::is_mark(p));
    for (index, part) in turning.filter(|(_, p)| p.id != "belt-tooth") {
        let key = occurrence(&mut seen, part.id);
        let went = state.turned.get(&key).map_or(0.0, |last| (part.angle - last) / std::f64::consts::TAU);
        if look::is_mark(part) {
            fades.insert(index, replay::mark_seen(went));
        }
        spins.insert(index, went);
        turned.insert(key, part.angle);
    }
    state.turned = turned;
    let touching = marks::touching(scene);
    let faulty = marks::faults(state, scene);
    let blurred = state.overlays.blur && state.posed.is_none();
    let belt_cut = marks::belt_cut(state);
    let field = if line { Field::Off } else { state.overlays.field };
    if field != Field::Off {
        let mut high = state.overlays.field_top;
        if field == Field::Temperature {
            for path in &scene.paths {
                if let Some(t) = path.peak() {
                    high = high.max(t as f32)
                }
            }
        }
        state.overlays.field_top = field.top(&scene.parts, high);
    }
    let eye = state.orbit.target + state.orbit.rotation() * Vec3::Z * state.orbit.distance;
    let order = load_order(state, scene);
    let show_keys = (!state.shown.all()).then(|| shown::keys(&scene.parts));
    let meshed = belt::meshed(&scene.parts);
    let mut tints = state.tints.clone();
    tints.resize(scene.parts.len(), (Color::WHITE, false));
    for (index, (part, (entity, material))) in scene.parts.iter().zip(&state.parts).enumerate() {
        // Visibility is synchronised separately. A restored part will take
        // its current pose and finish here on the same frame.
        if show_keys.as_ref().is_some_and(|keys| !state.shown.has(keys[index])) {
            continue;
        }
        let (mut cad, mut design, mut share) = (false, None, 1.0);
        if let Ok((mut transform, file, drawn)) = transforms.get_mut(*entity) {
            // A CAD mesh is drawn at its true size, and so is a part's own, stretched only until it is made anew.
            let mut stands = match file {
                Some(cad) => part_transform(part).with_scale(Vec3::ONE) * cad.1,
                None => look::place(part),
            };
            // Drawn by what goes on inside it; a rope's strips are drawn as one line, each in its one colour (`lines`).
            if let Some(drawn) = drawn.filter(|d| d.design != Design::Line && field.varies(part)) {
                let mesh = if drawn.design == Design::Field { bodies.get(*entity).ok() } else { None };
                let mut mesh = mesh.and_then(|Mesh3d(mesh)| meshes.get_mut(mesh));
                let made = field::draw(field, part, state.overlays.field_top, eye, mesh.as_deref_mut());
                drop(mesh);
                if let Some((place, new)) = made {
                    transform.set_if_neq(place);
                    if let Some(new) = new {
                        let looks = (Mesh3d(meshes.add(new)), MeshMaterial3d(textures.field.clone()));
                        let drawn = Drawn { design: Design::Field, ..*drawn };
                        commands.entity(*entity).despawn_related::<Children>().insert((drawn, looks));
                    }
                    continue;
                }
            }
            if let Some(drawn) = drawn.filter(|d| !matches!(d.design, Design::Belt | Design::Line)) {
                let size = look::size_of(part);
                let mut made = drawn.made;
                // A plate cut otherwise than it was is another solid.
                // Without the blur, and in a picture that is the mean of many, everything stands where it is.
                let spin = if blurred { spins.get(&index).copied().unwrap_or(0.0) } else { 0.0 };
                let design = match drawn.design {
                    Design::Plate(_) => look::cut_of(part),
                    Design::Field => look::design(part, &scene.parts),
                    design => motion::design(design, size, spin),
                };
                if let (Design::Pulley(_) | Design::Pinion(_), Some(turn)) = (design, meshed.get(&index)) {
                    stands.rotation *= *turn;
                }
                if matches!(design, Design::SpunPulley(_) | Design::SpunPinion(_) | Design::SpunScrew(_)) {
                    // Round, it need not turn: its motion vectors are those of its travel.
                    stands.rotation = look::place(&Part { angle: 0.0, ..part.clone() }).rotation;
                }
                if !drawn.fits(size) || design != drawn.design {
                    made = size;
                    let anew = Drawn { made, design };
                    solids.dress(&mut commands.entity(*entity), anew, part, material, &mut meshes, &textures);
                }
                let (wider, seen) = seen_from.part(stands.translation, size);
                (stands.scale, share) = (size / made * wider, seen);
                if part.id == "belt-tooth" {
                    stands.scale.y *= belt::mark(part);
                }
            }
            // The scene has a cut belt's tooth marks where they were; its ends hang elsewhere (`belt::sync_belts`).
            let hidden = part.id == sim_app::cad::ROOM || (dressed.0 && !line && cad_view::STICKS.contains(&part.id));
            if hidden || (belt_cut && part.id == "belt-tooth") {
                stands.scale = Vec3::ZERO;
            }
            // Only what moved is worked out anew and sent to the graphics card.
            transform.set_if_neq(stands);
            (cad, design) = (file.is_some(), drawn.map(|d| d.design));
        }
        // The load view's colour in place of the part's own; x-ray: CAD parts see-through, to show the belt and pulleys they hide.
        let load = load_color(state, scene, &order, index);
        // Red: the part that touches an obstacle, and in part one a fault acts on.
        let bad = if touching == Some(index) {
            Some(palette(ui::over_limit()))
        } else {
            faulty.iter().any(|(i, _)| *i == index).then(|| part_color(part).mix(&palette(ui::over_limit()), 0.7))
        };
        // A meaning colour (heat, load, belt tension) is drawn as matt paint on every part: on metal the same colour
        // would read differently on a profile than on a motor.
        // Cyan: what the lesson under way speaks of.
        let lit = state.model.lit(part.id).then(|| part_color(part).mix(&palette(ui::measured()), 0.7));
        let meaning = bad.or(lit).or(load).or((part.heat.is_some() || part.highlight != 0.0).then(|| part_color(part)));
        let finish = match meaning {
            Some(_) => look::MEANING,
            None => look::finish(part, design.unwrap_or_else(|| look::design(part, &[]))),
        };
        let own = meaning.unwrap_or_else(|| finish.tint(look::color(part)));
        tints[index] = (own, meaning.is_some());
        if !cad && matches!(design, Some(Design::Belt | Design::Line)) {
            continue;
        }
        // Sight glass. Keep a measurement or alarm opaque on it.
        let opacity = if meaning.is_none() && look::is(part, &["glass"]) { 0.52 } else { 1.0 };
        let fades = fades.remove(&index).unwrap_or(1.0) * share * opacity;
        let (color, mode) = if cad && state.overlays.xray {
            (own.with_alpha(0.18), AlphaMode::Blend)
        } else if fades < 1.0 {
            (own.with_alpha(fades), AlphaMode::Blend)
        } else {
            (own, AlphaMode::Opaque)
        };
        // Only where something changed, so that the other materials are not sent to the graphics card again.
        if materials.get(material).is_some_and(|m| {
            m.base_color != color
                || m.alpha_mode != mode
                || [m.metallic, m.perceptual_roughness] != [finish.metallic, finish.roughness]
        }) && let Some(mut material) = materials.get_mut(material)
        {
            (material.base_color, material.alpha_mode) = (color, mode);
            finish.apply(&mut material, &textures);
        }
    }
    state.tints = tints;
}

/// The faces of an obstacle of the config, as `fill_obstacles` draws them.
#[derive(Component)]
struct ObstacleFace(usize);

/// The obstacles of the config as translucent boxes, the colour of their edges (`draw_paths`): grey, red while a part
/// touches one. Solid enough to see where they stand, thin enough to see the machine behind them. One box per obstacle
/// of the scene shown, made anew when their number changes, moved and coloured every frame.
fn fill_obstacles(
    state: Res<State>,
    mut commands: Commands,
    shapes: Res<Shapes>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut faces: Local<Vec<(Entity, Handle<StandardMaterial>)>>,
    mut transforms: Query<&mut Transform, With<ObstacleFace>>,
) {
    let scene = &state.drawn;
    if faces.len() != scene.obstacles.len() {
        for (entity, _) in faces.drain(..) {
            commands.entity(entity).despawn();
        }
        for (i, obstacle) in scene.obstacles.iter().enumerate() {
            // Rough and unlit by reflections, so that the faces read as a tint and not as glass.
            let material = materials.add(StandardMaterial {
                alpha_mode: AlphaMode::Blend,
                perceptual_roughness: 1.0,
                reflectance: 0.0,
                ..default()
            });
            let place = Transform::from_translation(to_bevy(obstacle.aabb.centre))
                .with_scale(to_bevy(obstacle.aabb.size).abs());
            let entity = commands
                .spawn((
                    Mesh3d(shapes.cube.clone()),
                    MeshMaterial3d(material.clone()),
                    place,
                    ObstacleFace(i),
                    NotShadowCaster,
                ))
                .id();
            faces.push((entity, material));
        }
    }
    for (obstacle, (entity, material)) in scene.obstacles.iter().zip(faces.iter()) {
        if let Ok(mut transform) = transforms.get_mut(*entity) {
            // One off its belt is not there.
            let there = if obstacle.away { 0.0 } else { 1.0 };
            let place = Transform::from_translation(to_bevy(obstacle.aabb.centre));
            transform.set_if_neq(place.with_scale(to_bevy(obstacle.aabb.size).abs() * there));
        }
        let color = palette(if obstacle.contact { ui::over_limit() } else { ui::dim() }).with_alpha(0.22);
        if materials.get(material).is_some_and(|m| m.base_color != color)
            && let Some(mut m) = materials.get_mut(material)
        {
            m.base_color = color;
        }
    }
}

/// A part's key across scenes: its id and how many parts of that id came before it.
fn occurrence(seen: &mut std::collections::HashMap<&'static str, usize>, id: &'static str) -> (&'static str, usize) {
    let count = seen.entry(id).or_default();
    *count += 1;
    (id, *count - 1)
}

/// How far from the tool the camera stands at most when it begins to go with it, m.
const BY_THE_TOOL: f32 = 2.5;

/// Orbit with the left mouse button, pan with the right or middle one, zoom with the wheel, while the pointer is over
/// the 3D view. A click there without dragging picks the part under the pointer, or on empty space lets go of the one
/// picked; a double click brings the camera to the part, or on empty space back to the whole machine. A resize frames the
/// machine anew unless the user has moved the camera. The camera glides to where all this wants it (`Orbit::towards`).
#[allow(clippy::too_many_arguments)]
#[allow(clippy::type_complexity)]
fn orbit_camera(
    mut state: ResMut<State>,
    camera: Single<(&mut Transform, &Camera, &GlobalTransform), With<WorldCamera>>,
    window: Single<&Window, With<PrimaryWindow>>,
    (buttons, motion, scroll, touches, mut pinches, pads): (
        Res<ButtonInput<MouseButton>>,
        Res<AccumulatedMouseMotion>,
        Res<AccumulatedMouseScroll>,
        Res<Touches>,
        MessageReader<PinchGesture>,
        Query<&Gamepad>,
    ),
    (clock, mut times): (Res<Time<Real>>, ResMut<frames::FrameTimes>),
    mut contexts: EguiContexts,
    mut ray_cast: MeshRayCast,
    (parents, cad, belts): (Query<&ChildOf>, Query<(), With<CadPart>>, Query<&belt::Belt>),
    (links, faces): (Query<&cad_view::LinkMesh>, Query<&ObstacleFace>),
    ghosts: Query<
        (Has<ObstacleFace>, Has<marks::Annotation>),
        Or<(With<GhostPart>, With<ObstacleFace>, With<marks::Annotation>)>,
    >,
    // Where the left button went down over the view, and the point of the machine there, which a drag turns round.
    (mut pressed_at, mut pivot): (Local<Option<Vec2>>, Local<Option<Vec3>>),
    // The fingers that came down over the view, where each was last.
    (mut panning, mut fingers): (Local<bool>, Local<Vec<(u64, Vec2)>>),
    // The target dragged and where the pointer last looked at it.
    mut grabbed: Local<Option<(usize, Option<Ray3d>)>>,
    mut last_view: Local<(Vec2, bool)>,
    // When and where the last click was, for a double click; and where the tool was when the camera last went with it.
    (mut last_click, mut led): (Local<Option<(f64, Vec2)>>, Local<Option<Vec3>>),
) {
    let _input = times.input();
    let (mut camera, lens, seen_from) = camera.into_inner();
    let [left, top, right, bottom] = state.view_rect;
    // Over the view, but not over the controls that float on it, nor while a panel's control is being dragged.
    // The panels are drawn on egui's background layer; anything above it over the view (its controls, a menu, a
    // popup, a tooltip) takes the pointer, as does a control being dragged.
    let mut free = |at: Option<Vec2>| {
        let covered = contexts.ctx_mut().is_ok_and(|ctx| {
            let at = at.map(|p| egui::pos2(p.x, p.y)).or_else(|| ctx.input(|i| i.pointer.hover_pos()));
            let above = at.and_then(|p| ctx.layer_id_at(p)).is_some_and(|layer| layer.order != egui::Order::Background);
            above || ctx.egui_is_using_pointer()
        });
        let at = at.or(window.cursor_position());
        !covered && at.is_some_and(|p| p.x > left && p.x < right && p.y > top && p.y < bottom)
    };
    let over_view = free(None);
    // The point of the machine seen at a place in the window: not the floor's, the room's or a mark's.
    let on_machine = |ray_cast: &mut MeshRayCast, state: &State, at: Vec2| {
        let body = |e: Entity| !ghosts.contains(e) && state.floor.is_none_or(|floor| floor.0 != e);
        let ray = ray_at(lens, seen_from, state, at)?;
        let ray = state.overlays.section.map_or(Some(ray), |s| s.ray(ray))?;
        let settings = MeshRayCastSettings::default().with_filter(&body);
        ray_cast.cast_ray(ray, &settings).first().map(|(_, met)| met.point)
    };
    // The same for a zoom, and where nothing of the machine is, what is as deep in the view as the camera's target.
    let under = |ray_cast: &mut MeshRayCast, state: &State, at: Vec2| {
        on_machine(ray_cast, state, at).or_else(|| {
            let ray = ray_at(lens, seen_from, state, at)?;
            let deep = InfinitePlane3d::new(seen_from.back());
            Some(ray.get_point(ray.intersect_plane(state.orbit.target, deep)?))
        })
    };
    if buttons.just_pressed(MouseButton::Left) {
        *pressed_at = window.cursor_position().filter(|_| over_view);
        *pivot = pressed_at.and_then(|at| on_machine(&mut ray_cast, &state, at));
    }
    // While the machine is built on, the end of an axis's travel can be taken (within 14 pixels) and pulled along it; let
    // go, the machine has the stroke.
    if buttons.just_pressed(MouseButton::Left)
        && let Some(at) = pressed_at.as_ref().copied()
    {
        let seen = |p: [f64; 3]| on_screen(lens, seen_from, &state, to_bevy(p)).map(|s| s.distance(at));
        let near = state.model.stroke_handles().into_iter().filter_map(|h| Some((seen(h.to)?, h)));
        let nearest = near.min_by(|a, b| a.0.total_cmp(&b.0)).filter(|(d, _)| *d < 14.0);
        state.pull = nearest.map(|(_, h)| (h.clone(), h.stroke));
        if state.pull.is_some() {
            *pressed_at = None;
        }
    }
    if let (Some((handle, _)), Some(at)) = (state.pull.clone(), window.cursor_position())
        && let Some(ray) = ray_at(lens, seen_from, &state, at)
    {
        let scene = |v: Vec3| [v.x as f64, -v.z as f64, v.y as f64];
        let stroke = state.model.pulled(&handle, scene(ray.origin), scene(*ray.direction));
        state.pull = Some((handle, stroke));
    }
    if !buttons.pressed(MouseButton::Left)
        && let Some((handle, stroke)) = state.pull.take()
        && (stroke - handle.stroke).abs() > 1e-9
    {
        draw(&mut state, Draw::Stroke(handle.axis.into(), stroke));
    }
    // With the path switch on, a target in the view can be taken by its sphere (within 12 pixels) and dragged: the
    // pose follows where the pointer looks, and the camera does not turn.
    if buttons.just_pressed(MouseButton::Left)
        && state.panels.place
        && let Some(at) = pressed_at.as_ref().copied()
    {
        let seen = |p: [f64; 3]| on_screen(lens, seen_from, &state, to_bevy(p)).map(|s| s.distance(at));
        let nearest = state.model.waypoint_places().into_iter().enumerate().filter_map(|(i, p)| Some((i, seen(p)?)));
        *grabbed = nearest.min_by(|a, b| a.1.total_cmp(&b.1)).filter(|(_, d)| *d < 12.0).map(|(i, _)| (i, None));
        if grabbed.is_some() {
            *pressed_at = None;
        }
    }
    if !buttons.pressed(MouseButton::Left) {
        *grabbed = None;
    }
    if let (Some((i, last)), Some(at)) = (&mut *grabbed, window.cursor_position())
        && let Some(ray) = ray_at(lens, seen_from, &state, at)
        && last.replace(ray) != Some(ray)
    {
        let scene = |v: Vec3| [v.x as f64, -v.z as f64, v.y as f64];
        state.model.move_waypoint(*i, scene(ray.origin), scene(*ray.direction));
    }
    // A click, not the end of a turn of the camera: let go within a few pixels of where it was pressed.
    if buttons.just_released(MouseButton::Left)
        && let (Some(from), Some(at)) = (pressed_at.take(), window.cursor_position())
        && from.distance(at) < 4.0
        && !state.model.views.line_shown
    {
        // A CAD file shown in place of the machine has its faces picked, the machine's parts not.
        if state.model.views.cad_shown {
            let ray = ray_at(lens, seen_from, &state, at);
            let ray = ray.and_then(|ray| state.overlays.section.map_or(Some(ray), |s| s.ray(ray)));
            if let (Some(ray), Some(work)) = (ray, &mut state.model.views.cad) {
                let scene = |v: Vec3| [v.x as f64, -v.z as f64, v.y as f64];
                work.pick(scene(ray.origin), scene(*ray.direction));
            }
            return;
        }
        // With the path switch on, a click adds a target to the cycle where the pointer looks, and picks nothing.
        if state.panels.place {
            if let Some(ray) = ray_at(lens, seen_from, &state, at) {
                // Bevy's (x, y, z) is the scene's (x, z, -y): back again.
                let scene = |v: Vec3| [v.x as f64, -v.z as f64, v.y as f64];
                let after = state.panels.place_after;
                state.model.place_waypoint(scene(ray.origin), scene(*ray.direction), after);
            }
            return;
        }
        let measuring = state.measure.is_some();
        // On the coloured path (within 8 pixels of one of its points): that point is read out, nothing is picked.
        let on_path = state.model.path_colours().filter(|_| !measuring).and_then(|colours| {
            let seen = |p: &[f64; 3]| on_screen(lens, seen_from, &state, to_bevy(*p)).map(|s| s.distance(at));
            let nearest = colours.points.iter().enumerate().filter_map(|(i, p)| Some((i, seen(p)?)));
            nearest.min_by(|a, b| a.1.total_cmp(&b.1)).filter(|(_, d)| *d < 8.0).map(|(i, _)| i)
        });
        if let Some(i) = on_path {
            state.model.inputs.path_probe = Some(i);
            return;
        }
        // In x-ray the CAD parts are see-through: a click goes through them to the belt and pulleys they hide.
        let xray = state.overlays.xray;
        // The compared run's ghost is never picked, nor an obstacle's faces: they are not the machine's parts.
        // To be measured, obstacles and the stand are as good.
        let through = |e: Entity| {
            let aside =
                ghosts.get(e).is_ok_and(|(face, mark)| !(measuring && (face || (mark && state.stand == Some(e)))));
            !aside && !(xray && std::iter::once(e).chain(parents.iter_ancestors(e)).any(|a| cad.contains(a)))
        };
        let settings = MeshRayCastSettings::default().with_filter(&through);
        let look = ray_at(lens, seen_from, &state, at);
        // What the section takes away is looked through.
        let cut = look.and_then(|ray| state.overlays.section.map_or(Some(ray), |s| s.ray(ray)));
        let hit = cut.and_then(|ray| ray_cast.cast_ray(ray, &settings).first().cloned());
        // A CAD mesh's pieces are children of its part's entity, some levels down.
        let scene = &state.drawn;
        let index = hit.as_ref().and_then(|(hit, met)| {
            let (hit, point) = (*hit, met.point);
            // A belt or a cable is one mesh for all its strips, a cable's fittings its children.
            if let Some(belt) = std::iter::once(hit).chain(parents.iter_ancestors(hit)).find_map(|e| belts.get(e).ok())
            {
                return belt::nearest_strip(belt, &scene.parts, point);
            }
            std::iter::once(hit)
                .chain(parents.iter_ancestors(hit))
                .find_map(|e| state.parts.iter().position(|(part, _)| *part == e))
        });
        if measuring {
            let pick = cut.zip(hit).and_then(|(ray, (hit, mut met))| {
                // A cut face is no face of the mesh: looked at from behind, the look came in through the plane.
                let mut corners = met.triangle;
                if met.normal.dot(*ray.direction) > 0.0 && look != Some(ray) {
                    let plane = state.overlays.section.map_or(Vec4::Y, |s| s.plane()).truncate();
                    (met.point, met.normal, corners) = (ray.origin, plane, None);
                }
                let seen = |p: Vec3| on_screen(lens, seen_from, &state, p).map(|s| s.distance(at));
                let point = measure::snapped(met.point, corners, seen);
                let points = state.measure.as_ref().is_some_and(|m| m.between == measure::Between::Points);
                let on = if let Some(i) = index {
                    let id = scene.parts[i].id;
                    match look::design(&scene.parts[i], &[]) {
                        Design::Belt | Design::Line if points => measure::Anchor::Place,
                        _ => measure::Anchor::Part(id, scene.parts[..i].iter().filter(|p| p.id == id).count()),
                    }
                } else if let Some(link) =
                    std::iter::once(hit).chain(parents.iter_ancestors(hit)).find_map(|e| links.get(e).ok())
                {
                    measure::Anchor::Link(link.0)
                } else if let Ok(face) = faces.get(hit) {
                    measure::Anchor::Obstacle(face.0)
                } else if state.stand == Some(hit) {
                    measure::Anchor::Stand
                } else {
                    measure::Anchor::Floor
                };
                measure::Pick::new(on, scene, point, met.normal)
            });
            if let (Some(pick), Some(measure)) = (pick, &mut state.measure) {
                // A third pick starts anew; the same part twice has no distance.
                if measure.picks.len() > 1 {
                    measure.picks.clear();
                }
                if measure.between == measure::Between::Points || measure.picks.iter().all(|p| p.on != pick.on) {
                    measure.picks.push(pick);
                }
            }
            return;
        }
        let now = clock.elapsed_secs_f64();
        let twice = last_click.is_some_and(|(t, p)| now - t < orbit::DOUBLE_CLICK_S && p.distance(at) < 6.0);
        *last_click = (!twice).then_some((now, at));
        let focus = twice.then(|| index.and_then(|i| scene.parts.get(i)).map(part_transform));
        let ids = &state.part_ids;
        let picked = index.map(|i| (ids[i], ids[..i].iter().filter(|id| **id == ids[i]).count()));
        state.panels.part = picked;
        // Built on in the view, the carriage clicked is what the next axis goes on.
        if state.model.drawing.is_some()
            && let Some(body) = picked.and_then(|part| state.model.body_of(part))
        {
            state.model.draw(Draw::Select(Some(body)));
        }
        match focus {
            Some(Some(part)) => {
                state.orbit.target = part.translation;
                state.orbit.distance = (2.2 * part.scale.length()).clamp(0.25, 20.0);
                state.moved = true;
            }
            Some(None) => state.fit = true,
            None => {}
        }
    }
    for touch in touches.iter_just_pressed().filter(|t| free(Some(t.position()))) {
        if fingers.is_empty() {
            *pivot = on_machine(&mut ray_cast, &state, touch.position());
        }
        fingers.push((touch.id(), touch.position()));
    }
    fingers.retain(|(id, _)| touches.get_pressed(*id).is_some());
    let went: Vec<(Vec2, Vec2)> = fingers
        .iter_mut()
        .filter_map(|(id, last)| {
            touches.get_pressed(*id).map(|t| (std::mem::replace(last, t.position()), t.position()))
        })
        .collect();
    // A notch of the wheel a tenth nearer; a touchpad's pixels (which come by the hundred) 50 to a notch.
    let notches = match scroll.unit {
        MouseScrollUnit::Line => scroll.delta.y,
        MouseScrollUnit::Pixel => scroll.delta.y / 50.0,
    };
    let pinch: f32 = pinches.read().map(|p| p.0).sum();
    // How many times as far, and over which place in the window.
    let mut zoom = (0.9f32.powf(notches) * (1.0 - pinch).max(0.1), window.cursor_position().filter(|_| over_view));
    let mut slide = Vec2::ZERO;
    if let [(a, a_now), (b, b_now), ..] = went[..] {
        let (middle, factor) = orbit::pinched([a, b], [a_now, b_now]);
        (slide, zoom) = (middle, (factor, Some((a + b) / 2.0)));
    }
    let zoom = zoom.1.filter(|_| zoom.0 != 1.0).and_then(|at| Some((zoom.0, under(&mut ray_cast, &state, at)?)));
    let finger = if let [(from, to)] = went[..] { to - from } else { Vec2::ZERO };
    let state = &mut *state;
    // The camera goes with the tool: the first time to it, then every way it goes, at once.
    let tool = state.drawn.tool.filter(|_| state.overlays.follow).map(to_bevy);
    if let Some(tool) = tool {
        match led.replace(tool) {
            Some(last) => {
                state.orbit.target += tool - last;
                state.seen.iter_mut().for_each(|seen| seen.target += tool - last);
            }
            None => {
                state.orbit.target = tool;
                // In a hall framed whole a crane's hook is a few pixels. A picture's camera is given with its look.
                if state.posed.is_none() {
                    state.orbit.distance = state.orbit.distance.min(BY_THE_TOOL);
                }
            }
        }
        state.moved = true;
    } else {
        *led = None;
    }
    let before = state.orbit;
    let farthest = state.bounds.map_or(20.0, |(low, high)| (6.0 * (high - low).length()).max(20.0));
    let auto_turn = state.overlays.turntable && !state.moved && tool.is_none();
    let beside = hall::framed(state);
    let orbit = &mut state.orbit;
    // A drag turns or pans only where it started over the view: one from a panel or a control passing over the view
    // turned the camera.
    if buttons.any_just_pressed([MouseButton::Right, MouseButton::Middle]) {
        *panning = over_view;
    }
    if !buttons.any_pressed([MouseButton::Right, MouseButton::Middle]) {
        *panning = false;
    }
    let turning = buttons.pressed(MouseButton::Left) && pressed_at.is_some();
    // The presentation waits while the mouse turns the camera itself.
    if state.overlays.turntable && !turning {
        orbit.yaw = (orbit.yaw + orbit::TURNTABLE * clock.delta_secs()) % std::f32::consts::TAU;
    }
    let turn = if turning { motion.delta } else { Vec2::ZERO } + finger;
    if turn != Vec2::ZERO {
        // Going with the tool, it stays in the middle.
        let round = pivot.filter(|_| tool.is_none()).unwrap_or(orbit.target);
        *orbit = orbit.turned(-turn.x * 0.005, turn.y * 0.005, round);
    }
    // Panned so that the point under the pointer at the target's depth stays under it: the 45 degree field of view
    // spans the view's height.
    if *panning {
        slide += motion.delta;
    }
    if slide != Vec2::ZERO && bottom > top {
        *orbit = orbit.panned(slide / (bottom - top));
    }
    if let Some((factor, at)) = zoom {
        *orbit = orbit.zoomed(factor, if tool.is_some() { orbit.target } else { at }, farthest);
    }
    let mut pushes: Vec<orbit::Push> = pads.iter().map(held).collect();
    pushes.push(space_mouse::push());
    let pushed = pushes.iter().any(|push| *push != default()) && window.focused;
    if pushed {
        *orbit = pushes.into_iter().fold(*orbit, |orbit, push| orbit.pushed(push, clock.delta_secs(), farthest));
    }
    let rotation = orbit.rotation();
    // The presentation turns the camera, but does not take it away from the machine.
    state.moved |= pushed || turn != Vec2::ZERO || orbit.target != before.target || orbit.distance != before.distance;
    if right > left && bottom > top {
        let (size, ortho) = (Vec2::new(right - left, bottom - top), state.overlays.ortho);
        if state.fit || (auto_turn && !state.moved) || (!state.moved && *last_view != (size, ortho)) {
            let room = if state.posed.is_some() { [24.0; 2] } else { OVERLAY_ROOM };
            let free = room.map(|room| (1.0 - 2.0 * room / size.y).max(0.4));
            if let Some(framed) =
                orbit::frame(state.outline.iter().chain(&beside), rotation, size.x / size.y, free, ortho)
            {
                // Going with the tool, the tool stays in the middle.
                (orbit.target, orbit.distance) = (tool.unwrap_or(framed.0), framed.1);
                (state.fit, state.moved) = (false, tool.is_some());
            }
        }
        *last_view = (size, ortho);
    }
    // Without perspective the distance only sets the scale (`camera_projection`): the camera stands back far enough
    // to have the whole machine in front of it, so that zooming in does not cut it off.
    let back = if state.overlays.ortho { ortho_back(state.bounds) } else { 0.0 };
    // A picture is taken where the camera is to be: there is no gliding between the moments of a film.
    let glides = state.seen.filter(|_| state.posed.is_none());
    let seen = glides.map_or(*orbit, |seen| seen.towards(orbit, clock.delta_secs()));
    // Nothing to glide from before the machine is framed.
    state.seen = state.bounds.map(|_| seen);
    camera.rotation = seen.rotation();
    camera.translation = seen.target + camera.rotation * Vec3::new(0.0, 0.0, seen.distance + back);
}

/// What a gamepad's sticks and triggers ask of the camera: the right stick turns, the left one moves, the triggers zoom.
fn held(pad: &Gamepad) -> orbit::Push {
    let (turn, pan) = (pad.right_stick(), pad.left_stick());
    let trigger = |button| pad.get(button).unwrap_or(0.0);
    // The machine follows a stick as it follows a drag: right is right, and a stick's up is the view's up.
    orbit::Push {
        turn: -turn,
        pan: Vec2::new(pan.x, -pan.y),
        near: trigger(GamepadButton::RightTrigger2) - trigger(GamepadButton::LeftTrigger2),
    }
}

/// Where a point of the scene is seen in the window, in logical pixels.
fn on_screen(lens: &Camera, seen_from: &GlobalTransform, state: &State, point: Vec3) -> Option<Vec2> {
    let [left, top, ..] = state.view_rect;
    lens.world_to_viewport(seen_from, point).ok().map(|at| at + Vec2::new(left, top))
}

/// What the camera sees at a place in the window.
fn ray_at(lens: &Camera, seen_from: &GlobalTransform, state: &State, at: Vec2) -> Option<Ray3d> {
    let [left, top, ..] = state.view_rect;
    lens.viewport_to_world(seen_from, at - Vec2::new(left, top)).ok()
}

/// How many frames the window keeps drawing at full rate after the last input, and from the start: tooltips and
/// fades take a few, and the first frames lay the panels out and fit the camera.
const AWAKE_FRAMES: u32 = 45;

/// How long the idle window waits between two frames at most. It then looks for what the simulation and the
/// background jobs have produced, which no event announces; a result shows within this time.
const IDLE_WAIT: std::time::Duration = std::time::Duration::from_millis(250);

/// Something in the window moves by itself: the simulation runs (or the machine swings in its mode), the timeline
/// replays, the view is recorded or a video made of it, or a background job is under way, whose answer is waiting.
fn moving(state: &State) -> bool {
    !state.model.paused
        || state.mode_sent
        || state.ghost_job.is_some()
        || state.timeline.playing
        || state.overlays.turntable
        || state.seen.is_some_and(|seen| seen != state.orbit)
        || state.recording.is_some()
        || !state.encodings.is_empty()
        || state.shooting.progress().is_some()
        || state.cad_files.reading()
        || state.model.working()
        || (state.model.views.line_shown && state.model.views.recorded.as_ref().is_some_and(|r| r.playing))
}

/// The window's update rate: every frame while it is `busy` (something moves, or input came a moment ago), otherwise
/// one every `IDLE_WAIT` or when the window gets an event (a click, a key, the pointer over it, a resize). A paused,
/// untouched window then draws next to nothing, where the high dynamic range, the occlusion and the glow cost a frame
/// each.
fn winit_settings(busy: bool) -> WinitSettings {
    if busy {
        WinitSettings::game()
    } else {
        WinitSettings {
            focused_mode: UpdateMode::reactive(IDLE_WAIT),
            unfocused_mode: UpdateMode::reactive_low_power(std::time::Duration::from_secs(1)),
        }
    }
}

/// Sets the update rate (`winit_settings`) from whether the window is `moving`, was touched in the last
/// `AWAKE_FRAMES` frames, or is driven by the screenshot hook, which counts frames.
fn update_mode(
    state: Res<State>,
    mut settings: ResMut<WinitSettings>,
    window: Single<&Window, With<PrimaryWindow>>,
    buttons: Res<ButtonInput<MouseButton>>,
    keys: Res<ButtonInput<KeyCode>>,
    motion: Res<AccumulatedMouseMotion>,
    scroll: Res<AccumulatedMouseScroll>,
    (touches, pads): (Res<Touches>, Query<&Gamepad>),
    mut seen: Local<(u32, Option<Vec2>, UVec2)>,
    mut hooks: Local<Option<bool>>,
) {
    let hooks = *hooks.get_or_insert_with(|| std::env::var_os("SIM_APP_SCREENSHOT").is_some());
    let (since, cursor, size) = &mut *seen;
    let touched = window.cursor_position() != *cursor
        || window.physical_size() != *size
        || motion.delta != Vec2::ZERO
        || scroll.delta != Vec2::ZERO
        || touches.iter().next().is_some()
        || space_mouse::push() != default()
        || pads.iter().any(|pad| held(pad) != default())
        || buttons.get_just_pressed().next().is_some()
        || buttons.get_just_released().next().is_some()
        || keys.get_just_pressed().next().is_some()
        || keys.get_just_released().next().is_some();
    (*cursor, *size) = (window.cursor_position(), window.physical_size());
    *since = if touched { 0 } else { since.saturating_add(1) };
    let wanted = winit_settings(hooks || *since < AWAKE_FRAMES || moving(&state));
    if settings.focused_mode != wanted.focused_mode || settings.unfocused_mode != wanted.unfocused_mode {
        *settings = wanted;
    }
}

/// How much further back the parallel camera stands than the orbit's distance: the size of the box the machine fills.
fn ortho_back(bounds: Option<(Vec3, Vec3)>) -> f32 {
    bounds.map_or(5.0, |(low, high)| (high - low).length())
}

/// The camera's projection: perspective with a 45 degree field of view, or parallel with the same height of view at the
/// target's depth (`Overlays::ortho`).
fn camera_projection(state: Res<State>, camera: Single<&mut Projection, With<WorldCamera>>) {
    let mut projection = camera.into_inner();
    let ortho = matches!(*projection, Projection::Orthographic(_));
    if state.overlays.ortho {
        let back = ortho_back(state.bounds);
        let distance = state.seen.as_ref().unwrap_or(&state.orbit).distance;
        let height = 2.0 * distance * std::f32::consts::FRAC_PI_8.tan();
        // Reached every frame: only the scale changes with the zoom.
        *projection = Projection::Orthographic(OrthographicProjection {
            scaling_mode: ScalingMode::FixedVertical { viewport_height: height },
            far: 2.0 * back + 2.0 * distance + 10.0,
            ..OrthographicProjection::default_3d()
        });
    } else if ortho {
        *projection = Projection::default();
    }
}

/// A side panel's contents laid out in its width, never wider. A panel is as wide as what it holds: a row a little too
/// wide in one tab (a list at the end of a wrapped row) widened the tools panel by up to 160 pixels, taken from the
/// view, and it stayed so. Here the contents go into a child of the panel's width that takes no room of its own; what
/// does not fit is cut off at the edge, which the window tests look for
/// (`nothing_is_cut_off_or_overlaps_in_either_language`).
fn in_width<R>(ui: &mut egui::Ui, contents: impl FnOnce(&mut egui::Ui) -> R) -> R {
    let width = ui.available_width();
    let mut inside = ui.new_child(egui::UiBuilder::new().max_rect(ui.max_rect()));
    ui.allocate_space(egui::vec2(width, 0.0));
    contents(&mut inside)
}

fn panels(
    mut contexts: EguiContexts,
    mut state: ResMut<State>,
    camera: Single<(&Camera, &GlobalTransform), With<WorldCamera>>,
    mut window: Single<&mut Window, With<PrimaryWindow>>,
    (view_picture, tool_view, mut times): (Res<ViewPicture>, Res<ToolView>, ResMut<frames::FrameTimes>),
    mut commands: Commands,
    mut exit: MessageWriter<AppExit>,
    mut lettering: Local<Lettering>,
) -> Result {
    let (camera, camera_transform) = camera.into_inner();
    let ctx = contexts.ctx_mut()?;
    let state = &mut *state;
    let mut actions = std::mem::take(&mut state.plots.asked);
    let from_plots = actions.len();
    if !state.themed {
        ui::apply_theme(ctx, state.panels);
        state.themed = true;
    }
    numbers::set_mark(state.model.tr.tr("decimal-mark"));
    // A field that was left with what is no number has its old value again: said, or it would go unseen.
    if !ctx.text_edit_focused()
        && !state.plots.writing
        && let Some(text) = numbers::refused()
    {
        state.model.say(("ui-number-refused", text));
    }
    let mut root = egui::Ui::new(
        ctx.clone(),
        "root".into(),
        egui::UiBuilder::new().layer_id(egui::LayerId::background()).max_rect(ctx.viewport_rect()),
    );
    // The bar on top and the scopes below span the window; setup and tools flank the view between them.
    let edge = egui::Frame::new().fill(ui::graphite()).inner_margin(egui::Margin::symmetric(10, 6));
    // The simple mode has one panel, right of the view.
    let simple = state.panels.simple;
    if simple {
        state.model.poll_lesson();
        state.model.refresh_simple();
        if state.model.simple.start_again {
            actions.push(Action::StartSimple);
        }
    }
    let top = egui::Panel::top("bar")
        .exact_size(52.0f32.max(ui::sized(46.0)))
        .frame(edge)
        .show(&mut root, |ui| {
            let bar = if simple { ui::simple::bar } else { ui::top_bar };
            bar(ui, &state.model, state.panels, state.recording.is_some(), &mut actions)
        })
        .response
        .rect;
    let side = egui::Frame::new().fill(ui::graphite()).inner_margin(egui::Margin::same(10));
    let whole = ctx.viewport_rect();
    let steps = simple.then(|| {
        egui::Panel::right("steps")
            .resizable(false)
            .exact_size(ui::simple::panel_width(whole.width()))
            .frame(side)
            .show(&mut root, |ui| {
                in_width(ui, |ui| ui::simple::panel(ui, &state.model, state.panels, state.scroll, &mut actions))
            })
            .response
            .rect
    });
    let bottom = if simple {
        // What the app has to say there is said in the panel, in plain words; the messages stay for the expert's.
        egui::Rect::from_min_max(whole.left_bottom(), whole.right_bottom())
    } else if state.panels.apart {
        let row = egui::Panel::bottom("scopes-apart").exact_size(ui::sized(34.0)).frame(edge);
        row.show(&mut root, |ui| ui::scopes_apart(ui, &state.model, state.panels, &mut actions)).response.rect
    } else {
        egui::Panel::bottom("scopes")
            .resizable(true)
            .default_size(250.0)
            .frame(edge)
            .show(&mut root, |ui| {
                ui::scopes(ui, &state.model, state.timeline, state.panels, &mut actions);
                // The panel keeps its height whatever it holds: with the kept runs (none yet, or plots that shrink to
                // fit) it shrank to some 60 pixels and stayed so. Only where room is left: the scopes fill it, and an
                // allocation past the end grew the panel by a gap each frame.
                let room = ui.available_size();
                if room.y > 1.0 {
                    ui.allocate_space(room);
                }
            })
            .response
            .rect
    };
    let left = if simple {
        egui::Rect::from_min_max(whole.left_top(), whole.left_bottom())
    } else {
        egui::Panel::left("setup")
            .resizable(true)
            .default_size(270.0)
            .frame(side)
            .show(&mut root, |ui| in_width(ui, |ui| ui::setup(ui, &state.model, state.panels, &mut actions)))
            .response
            .rect
    };
    let scene = &state.drawn;
    let right = steps.unwrap_or_else(|| {
        egui::Panel::right("tools")
            .resizable(true)
            .default_size(430.0)
            .frame(side)
            .show(&mut root, |ui| {
                in_width(ui, |ui| {
                    let ghost = state.ghost.is_some();
                    ui::tools(
                        ui,
                        &state.model,
                        (scene, state.cad_files.library.as_deref()),
                        state.panels,
                        &mut actions,
                        state.scroll,
                        ghost,
                        state.overlays.tolerance,
                    )
                })
            })
            .response
            .rect
    });

    // The 3D view fills what the panels leave free, in whole pixels, so that its picture's meet the screen's.
    let whole = |v: f32| (v * window.scale_factor()).round() / window.scale_factor();
    let (view_top, view_bottom) = (whole(top.bottom()), whole(bottom.top()));
    state.view_rect = [whole(left.right()), view_top, whole(right.left()), view_bottom];
    let view =
        egui::Rect::from_min_max(egui::pos2(state.view_rect[0], view_top), egui::pos2(state.view_rect[2], view_bottom));
    if view.is_positive() {
        let all = egui::Rect::from_min_max(egui::Pos2::ZERO, egui::pos2(1.0, 1.0));
        root.painter().image(view_picture.0, view, all, egui::Color32::WHITE);
    }
    // The view's own controls float over its top left corner. While recording, they, the timeline and the tool
    // view are hidden, so that the frames show the view alone; Stop is then in the top bar.
    let recording = state.recording.is_some();
    let controls = (!recording).then(|| {
        egui::Area::new("view-controls".into())
            .fixed_pos(egui::pos2(left.right() + 10.0, view_top + 10.0))
            .show(ctx, |ui| {
                let compared = state
                    .compared
                    .get_or_insert_with(|| Other::Effect(format!("effects.{}", state.model.inputs.compare_effect)));
                let view = ui::ViewInfo {
                    has_mode: state.has_mode,
                    can_trace: state.can_trace,
                    range: match state.overlays.trail {
                        // In a cycle the line shown is the last seconds' (`draw_paths`), which has the speed alone.
                        by if state.model.trail.is_none() => (by == ui::TrailColor::Speed)
                            .then(|| trail_range(&marks::recent(&state.recorded), by))
                            .flatten(),
                        _ => state.trail.range(),
                    },
                    compare: (state.ghost.is_some() || state.ghost_job.is_some(), compared),
                    starting: state.ghost_job.is_some(),
                    recording: state.recording.is_some(),
                    saved: views_of(&state.views, state.model.entry.id).map(|v| v.name.as_str()).collect(),
                    shooting: &state.shooting,
                    panels: state.panels,
                    time: state.timeline.time,
                    looked: ui::inspect::Looked {
                        scene,
                        bounds: state.bounds,
                        shown: &state.shown,
                        measure: state.measure.as_ref(),
                        reading: state.reading,
                    },
                };
                // Within the view: in German in a narrow window its rows ran over the tools panel; now they wrap.
                let room = egui::vec2((right.left() - left.right() - 36.0).max(100.0), ui.available_height());
                ui.allocate_ui(room, |ui| {
                    ui::view_controls(ui, &state.model, state.overlays, view, simple, &mut actions);
                    if state.overlays.frames && !simple {
                        frames::show(ui, &times, &|key| state.model.tr.tr(key).to_string());
                    }
                })
            })
            .response
            .rect
    });
    // The timeline floats over the view's bottom edge, once there is a scene to go back to.
    let span = state.recorded.front().zip(state.recorded.back()).map(|((first, _), (last, _))| (*first, *last));
    let line = state.model.views.machine_hidden();
    let span = span.filter(|_| !simple && !line);
    let timeline = span.filter(|_| !recording).map(|span| {
        let width = (right.left() - left.right() - 36.0).max(100.0);
        let area = egui::Area::new("timeline".into())
            .pivot(egui::Align2::LEFT_BOTTOM)
            .fixed_pos(egui::pos2(left.right() + 10.0, view_bottom - 10.0));
        let shown = area.show(ctx, |ui| {
            ui::cycle::bars(ui, &state.model, state.panels, state.timeline.time.is_none(), width, &mut actions);
            ui::timeline(ui, &state.model, state.timeline, span, width, &mut actions)
        });
        shown.response.rect
    });
    // The tool view in the view's bottom right corner, above the timeline.
    let tool_picture = (state.overlays.tool_view && state.drawn.tool.is_some() && !recording && !simple).then(|| {
        let above = timeline.map_or(view_bottom, |t| t.top()) - 8.0;
        let area = egui::Area::new("tool-view".into())
            .pivot(egui::Align2::RIGHT_BOTTOM)
            .fixed_pos(egui::pos2(right.left() - 10.0, above));
        let frame = egui::Frame::new().stroke(egui::Stroke::new(1.0, ui::machined())).corner_radius(3);
        area.show(ctx, |ui| frame.show(ui, |ui| ui.image((tool_view.0, TOOL_VIEW_SIZE)))).response.rect
    });
    // The first-run hint, beside the part of the panel it is about.
    let hint = (simple && !recording && state.panels.look.hint.is_some()).then(|| {
        let area = egui::Area::new("first-hint".into())
            .pivot(egui::Align2::RIGHT_TOP)
            .fixed_pos(egui::pos2(right.left() - 16.0, view_top + 16.0));
        area.show(ctx, |ui| ui::simple::hints(ui, &state.model, state.panels, &mut actions)).response.rect
    });
    // The arrow keys step while the pointer is over the view (or the timeline on it) and no field takes the keys.
    let [view_left, view_top, view_right, view_bottom] = state.view_rect;
    let over_view = ctx
        .input(|i| i.pointer.hover_pos())
        .is_some_and(|p| p.x > view_left && p.x < view_right && p.y > view_top && p.y < view_bottom);
    if span.is_some() && over_view && ctx.memory(|m| m.focused().is_none()) {
        let (back, on) = ctx.input(|i| (i.key_pressed(egui::Key::ArrowLeft), i.key_pressed(egui::Key::ArrowRight)));
        if back || on {
            actions.push(Action::Step(on));
        }
    }

    state.covered = [controls, timeline, tool_picture, hint].into_iter().flatten().collect();
    let [x0, y0, x1, y1] = state.view_rect;
    let floating = Floating { view: egui::Rect::from_min_max(egui::pos2(x0, y0), egui::pos2(x1, y1)), above: timeline };
    annotate(ctx, state, (camera, camera_transform), floating, &mut lettering);

    if state.ask.is_none() && state.desk.left.is_empty() {
        let view = (state.overlays, state.measure.is_some());
        let _input = times.input();
        keys::pressed(ctx, &state.model, state.panels, state.timeline, view, span, &mut actions);
    }
    if let Some(draft) = state.desk.left.first() {
        ui::options::draft(ctx, &state.model, draft, state.desk.left.len() - 1, &mut actions);
    } else if let Some(over) = state.panels.over.filter(|_| state.ask.is_none()) {
        match over {
            ui::Over::Options => {
                ui::options::settings(ctx, &state.model, state.panels, state.desk.folder.as_deref(), &mut actions)
            }
            ui::Over::Help => ui::options::help(ctx, &state.model, state.panels, &mut actions),
            ui::Over::Export => {
                let [left, top, right, bottom] = state.view_rect;
                let of = ((right - left).max(1.0) / (bottom - top).max(1.0), state.model.performance_s());
                ui::export::window(ctx, &state.model, state.panels, &state.shooting, of, &mut actions)
            }
        }
    } else if let Some(ask) = &state.ask {
        let key = match ask {
            Ask::Machine(_) => "ui-unsaved-machine",
            Ask::Open(_) | Ask::New | Ask::Proposal(_) => "ui-unsaved-open",
            Ask::Close => "ui-unsaved-close",
        };
        ui::unsaved(ctx, &state.model, key, &mut actions);
    } else {
        ui::new_machine(ctx, &state.model, &mut actions);
        ui::fmu::window(ctx, &state.model, &mut actions);
        let [x0, y0, x1, y1] = state.view_rect;
        let view = egui::Rect::from_min_max(egui::pos2(x0, y0), egui::pos2(x1, y1));
        ui::schematic::window(ctx, &state.model, view, &mut actions);
    }

    for (i, action) in actions.into_iter().enumerate() {
        crash::note(&action);
        let model = &mut state.model;
        if left_behind(model, &action) {
            continue;
        }
        match action {
            Action::Machine(entry) if simple && model.only_sliders() => switch_machine(state, entry),
            Action::Machine(entry) if model.dirty() => state.ask = Some(Ask::Machine(entry)),
            Action::Machine(entry) => switch_machine(state, entry),
            Action::NewMachine if model.dirty() => state.ask = Some(Ask::New),
            Action::NewMachine => new_machine(state),
            Action::Draw(what) => draw(state, what),
            Action::OpenAssembly(carrier, upright) => {
                let picked = desk::dialog().add_filter("toml", &["toml"]).pick_file();
                match picked.map(sim_core::files::read_to_string) {
                    Some(Ok(part)) => draw(state, Draw::Insert(part, carrier, upright)),
                    Some(Err(e)) => model.messages.push(("ui-file-unreadable", e.to_string())),
                    None => {}
                }
            }
            Action::SaveAssembly(axis) => {
                let part = model.drawing.as_ref().map(|d| sim_app::schematic::assembly(&d.text, &axis));
                match part {
                    Some(Ok(part)) => {
                        if let Some(path) = save_path("toml", "toml", &format!("axis-{axis}.toml")) {
                            match sim_core::files::write_atomic(&path, &part) {
                                Ok(()) => model.messages.push(("schematic-axis-kept", path.display().to_string())),
                                Err(e) => model.messages.push(("ui-export-failed", format!("{}: {e}", path.display()))),
                            }
                        }
                    }
                    Some(Err(e)) => model.messages.push(e),
                    None => {}
                }
            }
            Action::TakeOver(what @ (TakeOver::Proposal(_) | TakeOver::Variant(_))) => {
                if model.dirty() && !(simple && model.only_sliders()) {
                    state.ask = Some(Ask::Proposal(what));
                } else {
                    open_proposal(state, what);
                }
            }
            Action::Project(action) => project(model, action),
            Action::Practice(action) => practice(model, action),
            Action::Cad(CadAction::Pick) => {
                if let Some(path) = desk::dialog().add_filter("STEP", &["step", "stp"]).pick_file() {
                    model.inputs.cad_file = path.display().to_string();
                    model.views.start(ViewJob::Cad, model.entry, &model.config, &model.inputs);
                }
            }
            Action::Cad(CadAction::LoadPlan) => {
                if let Some(path) = desk::dialog().add_filter("toml", &["toml"]).pick_file() {
                    model.load_cad_plan(&path.display().to_string());
                }
            }
            Action::Cad(CadAction::SavePlan) => {
                if let Some(path) = save_path("toml", "toml", "cad-plan.toml") {
                    model.save_cad_plan(&path.display().to_string());
                }
            }
            Action::Cad(CadAction::Build) => {
                if let Some(path) = save_path("toml", "toml", "machine.toml") {
                    model.build_cad(&path.display().to_string());
                }
            }
            Action::Cad(action) => model.cad(action),
            Action::TakeOver(what) => model.take_over(what),
            Action::Undo => model.undo(),
            Action::Redo => model.redo(),
            Action::Answer(answer) => {
                let Some(ask) = state.ask.clone() else { continue };
                let go = match answer {
                    ui::Answer::Cancel => {
                        state.ask = None;
                        false
                    }
                    ui::Answer::Discard => true,
                    ui::Answer::Save => save_first(state, matches!(ask, Ask::Open(_))),
                };
                if go {
                    state.ask = None;
                    match ask {
                        Ask::Machine(entry) => switch_machine(state, entry),
                        Ask::Open(path) => open_file(state, &path),
                        Ask::New => new_machine(state),
                        Ask::Proposal(what) => open_proposal(state, what),
                        Ask::Close => {
                            exit.write(AppExit::Success);
                        }
                    }
                }
            }
            Action::Language(lang) => {
                model.set_language(lang);
                window.title = model.tr.tr("ui-window-title").into();
            }
            Action::Pause(paused) => {
                // While scrubbing the simulation is held for the timeline: Pause or Resume means the live run.
                if state.timeline.time.is_some() {
                    go_live(state);
                }
                state.model.set_paused(paused);
            }
            Action::Speed(speed) => model.set_speed(speed),
            Action::View(yaw, pitch) => {
                (state.orbit.yaw, state.orbit.pitch) = (yaw.to_radians(), pitch.to_radians());
                state.fit = true;
            }
            Action::Overlays(overlays) => state.overlays = overlays,
            Action::Section => {
                state.overlays.section_offset = None;
                let on = state.overlays.section.is_none();
                state.overlays.section = on.then(|| section::Section::through(state.bounds, 1));
            }
            Action::Measure(measure) => state.measure = measure,
            Action::Shown(shown) => state.shown = shown,
            what @ (Action::HidePicked | Action::IsolatePicked) => {
                let parts = &state.drawn.parts;
                let picked = state.panels.part.and_then(|(id, nth)| {
                    parts.iter().enumerate().filter(|(_, p)| p.id == id).nth(nth).map(|(i, _)| shown::keys(parts)[i])
                });
                match (picked, what) {
                    (Some(part), Action::HidePicked) => {
                        state.shown.show(part, false);
                        state.panels.part = None;
                    }
                    (Some(part), _) => state.shown = shown::Shown::alone(part),
                    (None, _) => state.model.say(("ui-parts-none-picked", String::new())),
                }
            }
            Action::Record(on) => set_recording(state, on),
            Action::CadPart(pick) => state.cad_files.pick = Some(pick),
            Action::Shoot(what) => export(state, what),
            Action::Timeline(timeline) => set_timeline(state, timeline),
            Action::Step(on) => {
                let Some((last, _)) = state.recorded.back() else { continue };
                // From live, a step back is to the scene before the newest.
                let now = state.timeline.time.unwrap_or(*last);
                let mut times = state.recorded.iter().map(|(t, _)| *t);
                let to = if on { times.find(|t| *t > now) } else { times.rfind(|t| *t < now) };
                if let Some(to) = to {
                    let timeline = ui::Timeline { time: Some(to), playing: false, ..state.timeline };
                    set_timeline(state, timeline);
                }
            }
            Action::Panels(panels) => {
                // Another theme is put in place next frame.
                state.themed &= panels.looks_like(state.panels);
                if !panels.simple {
                    end_lesson(state);
                }
                let model = &mut state.model;
                if panels.simple != state.panels.simple {
                    model.show_simple(panels.simple);
                    // The view has another size, and the simple mode no switches for the timeline, the mode shown and
                    // the compared run.
                    state.fit = true;
                    if panels.simple {
                        go_live(state);
                        state.overlays.mode = false;
                        end_ghost(state);
                    }
                }
                if panels.over == Some(ui::Over::Export) && state.panels.over != panels.over {
                    state.shooting.open(state.model.performance_s());
                }
                state.panels = panels;
            }
            Action::Exaggeration(factor) => model.set_exaggeration(factor),
            Action::SaveView(name) => save_view(state, name),
            Action::ShowView(i) => {
                let view = views_of(&state.views, state.model.entry.id).nth(i).cloned();
                if let Some(view) = view {
                    state.orbit = Orbit {
                        yaw: view.yaw as f32,
                        pitch: view.pitch as f32,
                        distance: view.distance as f32,
                        target: Vec3::from_array(view.target.map(|v| v as f32)),
                    };
                    (state.overlays.ortho, state.overlays.follow, state.overlays.turntable) =
                        (view.parallel, false, false);
                    (state.moved, state.fit) = (true, false);
                }
            }
            Action::ForgetView(i) => {
                let gone = views_of(&state.views, state.model.entry.id).nth(i).map(|v| v.name.clone());
                let machine = state.model.entry.id;
                state.views.retain(|v| v.machine != machine || Some(&v.name) != gone.as_ref());
            }
            Action::Compare(on, other) => {
                end_ghost(state);
                state.compared = Some(other.clone());
                if on {
                    start_ghost(state, other);
                }
            }
            Action::CompareFile => {
                if let Some(path) = desk::dialog().add_filter("toml", &["toml"]).pick_file() {
                    end_ghost(state);
                    start_ghost(state, Other::File(path));
                }
            }
            Action::Target(axis, value) => model.target[axis] = value,
            Action::Command(c) => command(state, c),
            Action::Param(path, value) => model.set_param(&path, value),
            Action::Obstacles(list) => model.set_obstacles(&list),
            Action::AddObstacle => model.add_obstacle(),
            Action::RemoveObstacle(i) => model.remove_obstacle(i),
            Action::Faults(list) => model.set_faults(&list),
            Action::AddFault(part, kind) => model.add_fault(&part, &kind),
            Action::DiagnoseFaults => model.diagnose_faults(),
            Action::RemoveFault(i) => model.remove_fault(i),
            Action::RemoveWaypoint(i) => model.remove_waypoint(i),
            Action::Segments(list, same) => model.write_segments(list, same.as_deref()),
            Action::FindRoute => model.find_route(),
            Action::ApplyRoute => model.apply_route(),
            Action::DiscardRoute => model.route = None,
            Action::Scope(scope, visible) => model.scopes[scope].visible = visible,
            Action::Window(seconds) => model.window_s = seconds,
            Action::Freeze(frozen) => model.set_frozen(frozen),
            Action::Export => {
                // Named after the date and time, so that successive exports do not overwrite each other.
                if let Some(path) = save_path("CSV", "csv", &format!("traces-{}.csv", video::now_stamp())) {
                    model.export_traces(&path);
                }
            }
            Action::ExportOverlay => {
                if let Some(path) = save_path("CSV", "csv", &format!("replay-overlay-{}.csv", video::now_stamp())) {
                    model.export_overlay(&path);
                }
            }
            Action::SavePlot(png, plot, rect) => {
                let (kind, extension) = if png { ("PNG", "png") } else { ("SVG", "svg") };
                let Some(path) = save_path(kind, extension, &format!("plot-{}.{extension}", video::now_stamp())) else {
                    continue;
                };
                if png {
                    let main = (Screenshot::primary_window(), window.scale_factor());
                    let (shot, scale) = state.plots.picture().filter(|_| i < from_plots).unwrap_or(main);
                    let area = [rect.left(), rect.top(), rect.width(), rect.height()]
                        .map(|v| (v * scale).round().max(0.0) as u32);
                    let saver = video::picture_saver(area, path, state.notes.clone());
                    commands.spawn(shot).observe(saver);
                } else {
                    let message = match sim_core::files::write_atomic(&path, plot.svg()) {
                        Ok(()) => ("ui-plot-saved", path.display().to_string()),
                        Err(e) => ("ui-export-failed", format!("{}: {e}", path.display())),
                    };
                    model.messages.push(message);
                }
            }
            Action::Units(units) => model.units = units,
            Action::Cursors(cursors) => model.math.cursors = cursors,
            Action::Formulas(formulas) => model.math.formulas = formulas,
            Action::KeepLive => model.keep_live(),
            Action::KeepGhost => keep_ghost(state),
            Action::RecordRun => {
                let (set, file) = (model.inputs.run_set.clone(), model.inputs.run_file.clone());
                model.record_run(&set, &file);
            }
            Action::RunShown(i, shown) => model.runs.set_shown(i, shown),
            Action::RunReference(i) => model.runs.set_reference(i),
            Action::RemoveRun(i) => model.runs.remove(i),
            Action::ExportReport => {
                // The dialog holds up the window until it is closed, as the config's does.
                let picked = desk::dialog()
                    .add_filter("PDF", &["pdf"])
                    .add_filter("HTML", &["html"])
                    .set_file_name("sizing-report.pdf")
                    .save_file();
                if let Some(path) = picked {
                    model.export_report(&path.display().to_string());
                }
            }
            Action::ExportCad => {
                let picked = desk::dialog()
                    .add_filter("STEP", &["step", "stp"])
                    .add_filter("GLB", &["glb"])
                    .add_filter("3MF", &["3mf"])
                    .set_file_name(format!("{}.step", model.entry.id))
                    .save_file();
                if let Some(path) = picked {
                    model.export_cad(&path.display().to_string());
                }
            }
            Action::ExportFor => {
                let picked = desk::dialog()
                    .add_filter("MuJoCo", &["xml"])
                    .add_filter("URDF", &["urdf"])
                    .add_filter("ROS 2", &["zip"])
                    .add_filter("JointTrajectory", &["yaml", "yml"])
                    .add_filter("KUKA KRL", &["src"])
                    .add_filter("ABB RAPID", &["mod"])
                    .add_filter("G-code", &["nc", "ngc", "gcode"])
                    .set_file_name(format!("{}.xml", model.entry.id))
                    .save_file();
                if let Some(path) = picked {
                    model.export_for(&path.display().to_string());
                }
            }
            Action::OpenFmu => model.open_fmu(),
            Action::ExportFmu(package) => {
                let picked = desk::dialog()
                    .add_filter(package.extension().to_uppercase(), &[package.extension()])
                    .set_file_name(format!("{}.{}", model.entry.id, package.extension()))
                    .save_file();
                if let Some(path) = picked {
                    model.export_fmu(&path.display().to_string(), package);
                }
            }
            Action::ExportLinear(friction) => {
                let picked = desk::dialog()
                    .add_filter("MATLAB", &["m"])
                    .add_filter("py", &["py"])
                    .set_file_name("model.m")
                    .save_file();
                if let Some(path) = picked {
                    model.export_linear(&path.display().to_string(), friction);
                }
            }
            Action::TuningAxis(axis) => model.tuning_axis = axis,
            Action::RunTuning => model.run_tuning(model.tuning_axis),
            Action::CloseTuning => model.tuning = None,
            Action::Loop(action) => loop_view::apply(model, action),
            Action::Inputs(inputs) => model.inputs = inputs,
            Action::RunAnalysis(kind) => model.run_analysis(kind),
            Action::Cancel(job) => model.cancel_job(job),
            Action::ApplyOptimised => model.apply_optimised(),
            Action::UseCandidate(row) => model.use_candidate(row),
            Action::ShowLine(shown) => {
                model.views.line_shown = shown && model.views.recorded.is_some();
                model.views.cad_shown &= !shown;
            }
            Action::PlayLine(time, playing) => {
                if let Some(r) = &mut model.views.recorded {
                    (r.time, r.playing) = (time.clamp(0.0, r.length()), playing);
                }
            }
            Action::RunView(kind) => {
                if kind == ViewJob::FullPhysics {
                    model.assume();
                }
                model.views.start(kind, model.entry, &model.config, &model.inputs);
            }
            Action::OpenConfig(dialog) => {
                if let Some(path) = config_path(model, dialog, false, &model.inputs.config_file) {
                    if model.dirty() {
                        state.ask = Some(Ask::Open(path));
                    } else {
                        open_file(state, &path);
                    }
                }
            }
            Action::Save => drop(save_first(state, true)),
            Action::Folder(what) => {
                if let Err(message) = state.desk.folders(what) {
                    state.model.say(message);
                }
            }
            Action::Draft(answer) => desk::answer(state, answer),
            Action::SaveConfig(dialog) => {
                if let Some(path) = config_path(model, dialog, true, &model.inputs.config_file) {
                    model.save_config(&path);
                }
            }
            Action::ApplyParts => model.apply_parts(),
            Action::SetValue => {
                let assignment = model.inputs.assignment.clone();
                model.set_value(&assignment);
            }
            Action::CloseAnalysis => model.clear_analysis(),
            Action::Clear(kind) => model.clear(kind),
            Action::ClearMessages => model.messages.clear(),
            Action::FindModes => model.find_modes(),
            Action::PickMode(i) => {
                model.pick_mode(i);
                // A mode picked is shown at once; letting go of it shows the machine's own, as the switch says.
                state.overlays.mode |= i.is_some();
            }
            Action::TraceBands => model.trace_bands(),
            Action::Dial(i, value) => model.set_dial(i, value),
            Action::Lesson(Some(i)) => {
                model.start_lesson(i, state.overlays.ability);
                show_opened(state);
            }
            Action::Lesson(None) => end_lesson(state),
            Action::LessonStep(i) => {
                model.lesson_step(i);
                show_opened(state);
            }
            Action::LessonValue(value) => model.lesson_value(value),
            Action::Broken(i, broken) => model.set_broken(i, broken),
            Action::StartSimple => {
                go_live(state);
                state.model.start_simple();
                show_opened(state);
            }
            Action::MakeItWork => model.make_it_work(),
        }
    }
    Ok(())
}

/// What is written over the 3D view, from one frame to the next: where each label stood, and what of the picture is covered.
#[derive(Default)]
struct Lettering {
    places: std::collections::HashMap<labels::Key, labels::Place>,
    cover: Option<Covered>,
}

/// Where that is written: over the view, and over the timeline in it.
struct Floating {
    view: egui::Rect,
    above: Option<egui::Rect>,
}

/// Writes the values, limits and forces next to the parts they belong to, and draws the axes and the grid's scale in the
/// corner: over the window's view, and into a picture made of it (`shoot`).
fn annotate(
    ctx: &egui::Context,
    state: &State,
    (camera, camera_transform): (&Camera, &GlobalTransform),
    Floating { view, above }: Floating,
    lettering: &mut Lettering,
) {
    let Lettering { places: label_places, cover: last_cover } = lettering;
    let (scene, simple, line) = (state.said(), state.panels.simple, state.model.views.machine_hidden());
    // Live values next to the parts they belong to, e.g. each motor's speed.
    let painter = ctx.layer_painter(egui::LayerId::background());
    // Which labels keep their place when they crowd: a motor's first (`HIDDEN_LABEL_RADIUS` reaches the rest), then
    // the machine's other values, then the forces and the travel limits.
    let motor = |key: &str| state.model.session.motors.iter().any(|m| m.key == key);
    let values = scene
        .labels
        .iter()
        .map(|label| (u8::from(!motor(label.owner_key)), to_bevy(label.pos), ui::label_text(&state.model, label)))
        // What the section has taken away says nothing.
        .filter(|(_, at, _)| state.overlays.section.is_none_or(|section| !section.takes(*at)));
    // What the compared run has otherwise, and how far its tool is away, under that.
    let ghost = state.ghost.as_ref().and_then(|g| {
        let apart = match &state.posed {
            Some(posed) => posed.apart,
            None => g.apart(&state.model.track, state.timeline, state.now),
        };
        let text = ghost::legend(&state.model, &g.label, apart);
        Some((0, to_bevy(g.scene.tool?) - Vec3::Y * 0.12, text))
    });
    let aid = marks::scale(state.bounds);
    // Each force's value just past the tip of its arrow.
    let forces = scene.arrows.iter().filter(|_| state.overlays.forces).filter_map(|arrow| {
        let force = to_bevy(arrow.force);
        let size = force.length();
        let text = format!("{}  {:.0} {}", state.model.tr.tr(arrow.owner_key), size, "N");
        (size > 0.5).then(|| (2, to_bevy(arrow.pos) + force / size * (arrow_length(size) * aid + 0.03), text))
    });
    // Each motor's torque beside its arrow, and what a fault does to the part it acts on.
    let torques = if state.overlays.forces { marks::torques(state, scene) } else { Vec::new() };
    let torques = torques.into_iter().map(|(part, torque)| {
        let (place, reach) = marks::torque_place(&scene.parts[part]);
        (2, place * (Vec3::X * reach), format!("{torque:.2} {}", marks::TORQUE_UNIT))
    });
    let faults = marks::faults(state, scene).into_iter().map(|(part, fault)| {
        let place = part_transform(&scene.parts[part]);
        (0, place.translation, state.model.tr.tr_arg("ui-view-faulty", &fault))
    });
    let signs = marks::signs(state, scene).into_iter().map(|(place, text)| (0, place, text));
    // The clearance to the nearest obstacle in mm, at the middle of its line (`draw_paths`).
    let clearance = scene.clearance.map(|(from, to, gap)| {
        let middle = (to_bevy(from) + to_bevy(to)) / 2.0;
        (0, middle, state.model.tr.tr_arg("ui-clearance", &format!("{:.1}", gap * 1e3)))
    });
    // Each axis's limits at the ends of its travel (`draw_paths`), with the axis's name and unit.
    let travel = state.model.session.travel.iter().filter(|_| state.overlays.travel && !line).flat_map(|(i, line)| {
        let axis = &state.model.session.axes[*i];
        let name = state.model.tr.tr(axis.key);
        [(line[0], axis.min), (line[line.len() - 1], axis.max)]
            .map(|(end, limit)| (2, to_bevy(end), format!("{name} {limit:.3} {}", axis.unit)))
    });
    // What the measuring tool reads, at the middle of the way measured.
    let reading = state.reading.zip(state.measure.as_ref()).map(|(reading, measure)| {
        let text = ui::inspect::said(&state.model, measure.between, &reading).swap_remove(0);
        (labels::ASKED_FOR, (reading.from + reading.to) / 2.0, text)
    });
    // Each stroke that can be pulled, the one pulled as it would be.
    let strokes = state.model.stroke_handles().into_iter().filter(|_| !line).map(|h| {
        let stroke = state.pull.as_ref().filter(|(p, _)| p.axis == h.axis).map_or(h.stroke, |p| p.1);
        (0, to_bevy(h.end(stroke)), format!("{} {stroke:.3} {}", h.axis, "m"))
    });
    // Each label where its point is seen, if that is in the view.
    let mut labels: Vec<_> = values
        .chain(forces)
        .chain(torques)
        .chain(faults)
        .chain(signs)
        .chain(ghost)
        .chain(clearance)
        .chain(travel)
        .chain(strokes)
        .chain(reading)
        // The values are the expert's: no layperson's figures.
        .filter(|_| !simple)
        .enumerate()
        .filter_map(|(i, (rank, pos, text))| {
            let at = camera.world_to_viewport(camera_transform, pos).ok()?;
            let at = view.min + egui::vec2(at.x, at.y);
            view.contains(at).then(|| {
                (
                    (rank, i),
                    at,
                    painter.layout_no_wrap(
                        numbers::shown(&text),
                        egui::FontId::proportional(ui::sized(14.0)),
                        egui::Color32::WHITE,
                    ),
                )
            })
        })
        .collect();
    // By rank, each label where it is free of those placed before, of the view's controls and of the timeline.
    labels.sort_by_key(|l| l.0);
    let mut taken: Vec<egui::Rect> = state.covered.iter().map(|r| r.expand(4.0)).collect();
    // The view's aids in its bottom left corner, over the timeline: the axes' triad, and by it the grid's cell size.
    let mut corner = egui::pos2(view.left() + 10.0, above.map_or(view.bottom(), |t| t.top()) - 10.0);
    if state.overlays.triad {
        let (right, up) = (*camera_transform.right(), *camera_transform.up());
        let size = 36.0;
        let middle = corner + egui::vec2(size + 12.0, -size - 12.0);
        let frame = egui::Rect::from_center_size(middle, egui::Vec2::splat(2.0 * size + 24.0));
        painter.rect_filled(frame, 6.0, egui::Color32::from_rgba_unmultiplied(36, 40, 45, 140));
        // The farthest axis first, so that the nearer ones are drawn over it.
        let forward = *camera_transform.forward();
        let mut axes = [
            ([1.0, 0.0, 0.0], egui::Color32::from_rgb(235, 85, 85), "ui-view-axis-x"),
            ([0.0, 1.0, 0.0], egui::Color32::from_rgb(95, 205, 105), "ui-view-axis-y"),
            ([0.0, 0.0, 1.0], egui::Color32::from_rgb(95, 150, 245), "ui-view-axis-z"),
        ]
        .map(|(axis, color, key)| (to_bevy(axis), color, key));
        axes.sort_by(|a, b| b.0.dot(forward).total_cmp(&a.0.dot(forward)));
        for (axis, color, key) in axes {
            let along = egui::vec2(axis.dot(right), -axis.dot(up));
            let tip = middle + along * size;
            painter.line_segment([middle, tip], egui::Stroke::new(2.5, color));
            // The letter just past the tip, in the axis's direction (or above it, where the axis points at the eye).
            let away = if along.length() > 0.2 { along.normalized() } else { egui::vec2(0.0, -1.0) };
            let font = egui::FontId::proportional(ui::sized(13.0));
            painter.text(tip + away * 9.0, egui::Align2::CENTER_CENTER, state.model.tr.tr(key), font, color);
        }
        taken.push(frame.expand(4.0));
        corner.x = frame.right() + 8.0;
    }
    // The size of one cell of the floor's grid (`draw_paths`), in mm.
    if let (true, Some((_, _, width))) = (state.overlays.grid, state.floor) {
        let text = state.model.tr.tr_arg("ui-view-grid-spacing", &format!("{:.0}", ui::nice_spacing(width) * 1e3));
        let galley = painter.layout_no_wrap(text, egui::FontId::proportional(ui::sized(13.0)), egui::Color32::WHITE);
        let frame = egui::Rect::from_min_size(
            corner - egui::vec2(0.0, galley.size().y + 6.0),
            galley.size() + egui::vec2(10.0, 6.0),
        );
        painter.rect_filled(frame, 3.0, LABEL);
        painter.galley(frame.min + egui::vec2(5.0, 3.0), galley, egui::Color32::WHITE);
        taken.push(frame.expand(4.0));
    }
    let pointer = ctx.input(|i| i.pointer.hover_pos()).filter(|p| view.contains(*p));
    let mut hidden = None;
    let written = labels::written(&labels.iter().map(|l| l.0.0).collect::<Vec<_>>());
    let (shown, dots): (Vec<_>, Vec<_>) =
        labels.into_iter().partition(|l| l.0.0 <= written || l.0.0 >= labels::ASKED_FOR);
    let room_for = |galley: &std::sync::Arc<egui::Galley>| galley.size() + egui::vec2(10.0, 6.0);
    let wishes: Vec<_> =
        shown.iter().map(|(key, at, galley)| labels::Wish { key: *key, at: *at, size: room_for(galley) }).collect();
    if !wishes.is_empty() {
        covered(scene, view, camera, camera_transform, state, last_cover);
    }
    let cover = &last_cover.get_or_insert_with(|| Covered::nothing(view)).cover;
    let frames = labels::place(&wishes, view.shrink(4.0), &mut taken, cover, label_places);
    for ((_, at, galley), frame) in shown.into_iter().zip(frames).chain(dots.into_iter().map(|l| (l, None))) {
        let Some(frame) = frame else {
            // Not written: a dot where it belongs, and the label over everything while the pointer is on the dot.
            painter.circle(at, 3.5, LABEL, egui::Stroke::new(1.5, egui::Color32::WHITE));
            if pointer.is_some_and(|p| p.distance(at) < HIDDEN_LABEL_RADIUS) {
                let size = room_for(&galley);
                hidden = Some((at, galley, size));
            }
            continue;
        };
        // A thin line ties a label to its point.
        painter.line_segment([at, frame.clamp(at)], egui::Stroke::new(1.0, ui::dim()));
        painter.circle(at, 2.5, egui::Color32::WHITE, egui::Stroke::new(1.0, LABEL));
        painter.rect_filled(frame, 3.0, LABEL);
        painter.galley(frame.min + egui::vec2(5.0, 3.0), galley, egui::Color32::WHITE);
    }
    if let Some((at, galley, size)) = hidden {
        let front = ctx.layer_painter(egui::LayerId::new(egui::Order::Foreground, egui::Id::new("hidden-label")));
        let frame = egui::Rect::from_min_size(at + egui::vec2(8.0, -size.y - 4.0), size);
        front.rect_filled(frame, 3.0, LABEL);
        front.galley(frame.min + egui::vec2(5.0, 3.0), galley, egui::Color32::WHITE);
    }
}

/// The machine `entry` in place of the one shown, with its default config.
fn switch_machine(state: &mut State, entry: &'static sim_core::MachineEntry) {
    state.model.set_machine(entry);
    show_opened(state);
}

/// The view follows what was opened, if something was: at once where the model had it at once, else the frame it comes.
fn show_opened(state: &mut State) {
    let Some(opened) = state.model.opened.take() else { return };
    match opened {
        Opened::Lesson => return show_lesson(state),
        Opened::Start => {
            forget_run(state);
            state.timeline = ui::Timeline { time: None, playing: false, ..state.timeline };
            return state.recorded.clear();
        }
        Opened::Proposal => state.panels.look.task = false,
        Opened::Machine | Opened::File | Opened::New | Opened::Drawing => {}
    }
    if state.panels.simple && matches!(opened, Opened::Machine | Opened::Proposal) {
        state.model.show_simple(true);
    }
    show_anew(state);
}

/// Another machine is shown: forgets the drawn parts, so that the camera frames it; its scenes start anew, live.
fn show_anew(state: &mut State) {
    (state.model.views.line_shown, state.model.views.cad_shown) = (false, false);
    state.part_ids.clear();
    forget_run(state);
    state.panels.part = None;
    (state.shown, state.measure) = Default::default();
    go_live(state);
    // Paused, no sample arrives to show that time started again: drop the old run's scenes here.
    state.recorded.clear();
}

/// A step of the lesson under way is shown: its machine, seen from where the step looks, with what it draws at the tool.
fn show_lesson(state: &mut State) {
    let Some(course) = &state.model.course else { return };
    let step = &course.lesson.step[course.step];
    let (camera, ability) = (step.camera, step.ability());
    show_anew(state);
    state.overlays.ability = ability;
    if let Some([yaw, pitch]) = camera {
        (state.orbit.yaw, state.orbit.pitch) = (yaw.to_radians(), pitch.to_radians());
    }
    state.fit = true;
}

/// The lesson under way, if one is, ends: the user's machine is back, and what the view drew.
fn end_lesson(state: &mut State) {
    let before = state.model.course.as_ref().map(|c| c.ability_before);
    state.model.end_lesson();
    let Some(before) = before else { return };
    state.overlays.ability = before;
    show_anew(state);
}

/// Opens the config or machine file `path`, forgetting the drawn parts so that the camera frames the machine as the
/// file sets it up (another machine, where the file is of one).
fn open_file(state: &mut State, path: &str) {
    state.model.open_config(path);
    show_opened(state);
}

/// Makes and opens the machine of the "New machine" dialog, which closes where it opened; the camera frames it as
/// `open_file` does.
fn new_machine(state: &mut State) {
    let Some(form) = state.model.inputs.new_machine.clone() else { return };
    state.model.new_machine(&form);
    show_opened(state);
}

/// A change of the schematic; where it makes another machine, the view starts over with it.
fn draw(state: &mut State, what: Draw) {
    state.model.draw(what);
    show_opened(state);
}

/// What the project tab asks for (`sim_app::project`); the system's dialogs hold up the window until they are closed.
fn project(model: &mut Model, action: ProjectAction) {
    match action {
        ProjectAction::Pick => {
            if let Some(folder) = desk::dialog().pick_folder() {
                model.inputs.project.folder = folder.display().to_string();
            }
        }
        ProjectAction::New => model.new_project(),
        ProjectAction::Add => {
            if model.add_to_project() {
                model.views.start(ViewJob::Project, model.entry, &model.config, &model.inputs);
            }
        }
        ProjectAction::Status(i, status) => model.set_variant_status(i, status),
        ProjectAction::Offer(i) => {
            let dialog = desk::dialog().add_filter("PDF", &["pdf"]).add_filter("HTML", &["html"]);
            if let Some(path) = dialog.set_file_name("offer.pdf").save_file() {
                model.write_offer(i, &path.display().to_string());
            }
        }
    }
}

/// What the commissioning tab asks for besides its jobs; the system's dialogs hold up the window until they are closed.
fn practice(model: &mut Model, action: PracticeAction) {
    let text = |path: std::path::PathBuf| path.display().to_string();
    match action {
        PracticeAction::Pick(file) => {
            let files = desk::dialog();
            let form = &mut model.inputs.practice;
            match file {
                File::Fit => files.pick_file().map(|p| form.fit_file = text(p)),
                File::Check => files
                    .pick_files()
                    .map(|p| form.check_files = p.into_iter().map(text).collect::<Vec<_>>().join("; ")),
                File::Map => files.pick_file().map(|p| form.map_file = text(p)),
                File::Poses => files.pick_file().map(|p| form.poses_file = text(p)),
            };
        }
        PracticeAction::WriteRuns => {
            if let Some(folder) = desk::dialog().pick_folder() {
                model.write_runs(&text(folder));
            }
        }
        PracticeAction::WritePoses => {
            if let Some(path) = save_path("csv", "csv", "poses.csv") {
                model.write_poses(&text(path));
            }
        }
        PracticeAction::Report(kind) => {
            let dialog = desk::dialog().add_filter("PDF", &["pdf"]).add_filter("HTML", &["html"]);
            if let Some(path) = dialog.set_file_name("report.pdf").save_file() {
                model.write_study(kind, &text(path));
            }
        }
    }
}

/// Opens a proposal of the design search or a variant of the project in place of the machine shown.
fn open_proposal(state: &mut State, what: TakeOver) {
    state.model.open_proposal(what);
    show_opened(state);
}

/// The config goes to the file the field names, or to one the dialog is asked for where the field is empty, before
/// what would drop it goes on. With `opening` the field holds the file about to be opened, so the config goes to the
/// file it was last opened from or saved to instead (the dialog where there is none, or a JSON file). Whether it
/// does: not when the dialog is cancelled (the question stays), nor when the file cannot be written (the question
/// goes, with the reason among the messages).
fn save_first(state: &mut State, opening: bool) -> bool {
    let model = &mut state.model;
    let target = if opening { model.save_target() } else { Some(model.inputs.config_file.clone()) };
    // Opening, the field names the file about to be opened: the dialog does not start there.
    let start = if opening { model.save_suggestion() } else { model.inputs.config_file.clone() };
    let Some(path) = target.filter(|t| !t.is_empty()).or_else(|| config_path(model, true, true, &start)) else {
        return false;
    };
    model.save_config(&path);
    if !model.dirty() {
        return true;
    }
    state.ask = None;
    false
}

/// The window's close button: the app ends, unless the config has edits that no file has; then that is asked first.
/// (The window is not closed by the request itself: `main` turns that off.)
fn on_close_request(
    mut requests: MessageReader<bevy::window::WindowCloseRequested>,
    primary: Single<Entity, With<PrimaryWindow>>,
    mut state: ResMut<State>,
    mut exit: MessageWriter<AppExit>,
) {
    if !requests.read().any(|request| request.window == *primary) {
        return;
    }
    end_lesson(&mut state);
    if state.model.dirty() && !(state.panels.simple && state.model.only_sliders()) {
        state.ask = Some(Ask::Close);
    } else {
        exit.write(AppExit::Success);
    }
}

/// Moves the timeline, within what was recorded. Leaving the newest scene pauses the simulation, so that the
/// scopes' history stays where it was scrubbed; going live again pauses or runs it as it was before.
fn set_timeline(state: &mut State, mut timeline: ui::Timeline) {
    timeline.time = match (state.recorded.front(), state.recorded.back()) {
        (Some((first, _)), Some((last, _))) => timeline.time.map(|t| t.clamp(*first, *last)),
        _ => None,
    };
    match (state.timeline.time, timeline.time) {
        (None, Some(_)) => {
            state.was_paused = state.model.paused;
            state.model.set_paused(true);
        }
        (Some(_), None) => state.model.set_paused(state.was_paused),
        _ => {}
    }
    state.timeline = timeline;
}

/// The machine was started anew: its session knows nothing of the mode or of a path, and a run compared with the
/// one before says nothing about it.
fn forget_run(state: &mut State) {
    state.mode_sent = false;
    state.phase_sent = None;
    state.overlays.explode = None;
    end_ghost(state);
    state.trail_points.clear();
}

/// What the "Picture or video" dialog asks for.
fn export(state: &mut State, what: ui::export::Export) {
    use ui::export::Export;
    match what {
        Export::Form(form) => state.shooting.form = form,
        Export::Start => {
            let file = state.shooting.form.file();
            let named = format!("{}.{file}", state.model.entry.id);
            let folder = places::folder(state.desk.folder.as_deref(), places::Kind::Videos);
            let dialog = desk::dialog().add_filter(file, &[file]).set_file_name(named);
            // Where the recordings are, once there is such a folder.
            let dialog = match folder.filter(|folder| folder.is_dir()) {
                Some(folder) => dialog.set_directory(folder),
                None => dialog,
            };
            if let Some(path) = desk::picked(dialog.save_file()) {
                shoot_to(state, path);
            }
        }
        Export::Cancel => state.shooting.stop(),
        Export::Ffmpeg => {
            if let Some(path) = desk::dialog().pick_file() {
                state.shooting.chosen = Some(path.display().to_string());
                state.shooting.look();
            }
        }
    }
}

/// Has the view's picture or film made into `path`, and the dialog closed: the view says how far it is.
fn shoot_to(state: &mut State, path: std::path::PathBuf) {
    let order = state.shooting.form.order(shoot::Look::of(state), 0.0, path, state.shooting.ffmpeg.clone());
    state.shooting.start(order);
    state.panels.over = None;
}

/// Starts recording the view, or stops and has the video made.
fn set_recording(state: &mut State, on: bool) {
    match (on, state.recording.take()) {
        (true, None) => {
            let fps = video::RATES[usize::from(state.panels.smooth_video)];
            let ffmpeg = sim_app::film::find_ffmpeg(state.shooting.chosen.as_deref());
            let folder = places::ready(state.desk.folder.as_deref(), places::Kind::Videos);
            match folder.and_then(|folder| video::Recording::start(&folder, fps, ffmpeg)) {
                Ok(recording) => state.recording = Some(recording),
                Err(message) => state.model.messages.push(message),
            }
        }
        (false, Some(recording)) => state.encodings.push(recording.stop()),
        (_, kept) => state.recording = kept,
    }
}

/// While recording, a screenshot of the window for each frame due, cut to the 3D view; and the messages of videos
/// made.
fn record(
    mut state: ResMut<State>,
    mut commands: Commands,
    window: Single<&Window, With<PrimaryWindow>>,
    clear: Res<ClearColor>,
) {
    let state = &mut *state;
    if let Some(recording) = &mut state.recording {
        let due = recording.due();
        let scale = window.scale_factor();
        let [left, top, right, bottom] = state.view_rect.map(|v| (v * scale).round() as u32);
        let view = [left, top, right.saturating_sub(left), bottom.saturating_sub(top)];
        // Not before the panels have left the view room: the first frame fixes the video's size.
        if !due.is_empty() && view[2] >= 2 && view[3] >= 2 {
            commands.spawn(Screenshot::primary_window()).observe(recording.saver(
                view,
                clear.0.to_srgba().to_u8_array(),
                due,
            ));
        }
    }
    let mut done = Vec::new();
    if let Ok(mut notes) = state.notes.lock() {
        done.append(&mut notes);
    }
    state.encodings.retain_mut(|encoding| encoding.poll().map(|messages| done.extend(messages)).is_none());
    done.extend(state.shooting.poll(std::time::Duration::ZERO));
    state.model.messages.extend(done);
}

/// At the app's exit, however it comes (the window closed, the screenshot hook): a recording is stopped, its frames
/// still queued are written and the videos still being made are waited for a few seconds (`Encoding::finish`).
/// Their messages go to the terminal, since the window is gone.
fn finish_videos(mut exits: MessageReader<AppExit>, mut state: ResMut<State>) {
    if exits.read().next().is_none() {
        return;
    }
    set_recording(&mut state, false);
    // What there is of a picture or film is of no use, and is taken away by its own thread.
    state.shooting.stop();
    state.shooting.poll(std::time::Duration::from_secs(5));
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
    for encoding in std::mem::take(&mut state.encodings) {
        for (key, arg) in encoding.finish(deadline) {
            eprintln!("{}", state.model.tr.tr_arg(key, &arg));
        }
    }
}

/// Back to the newest scene, as the "Live" button does.
fn go_live(state: &mut State) {
    let live = ui::Timeline { time: None, playing: false, ..state.timeline };
    set_timeline(state, live);
}

/// A file to save to, from the system's dialog, starting with `name`; `None` where it is cancelled. The dialog holds
/// up the window until it is closed, as the config's does.
fn save_path(kind: &str, extension: &str, name: &str) -> Option<std::path::PathBuf> {
    desk::picked(desk::dialog().add_filter(kind, &[extension]).set_file_name(name).save_file())
}

/// The file the config file field names, or with `dialog` the one the system's file dialog is given (starting at
/// `start`, usually the field); `None` where it is cancelled. The dialog holds up the window until it is closed.
fn config_path(model: &Model, dialog: bool, save: bool, start: &str) -> Option<String> {
    let typed = std::path::Path::new(start);
    if !dialog {
        return Some(model.inputs.config_file.clone());
    }
    let mut files = desk::dialog().add_filter("toml", &["toml"]);
    // Machine files may be JSON (docs/machine-files.md); a config is saved as TOML.
    if !save {
        files = files.add_filter("json", &["json"]).add_filter("urdf", &["urdf"]);
    }
    if let Some(folder) = typed.parent().filter(|folder| folder.is_dir()) {
        files = files.set_directory(folder);
    }
    if let Some(name) = typed.file_name() {
        files = files.set_file_name(name.to_string_lossy());
    }
    let picked = desk::picked(if save { files.save_file() } else { files.pick_file() });
    picked.map(|path| path.display().to_string())
}

/// What a label over the 3D view stands on, white on it in either theme: nearly opaque, since what little shows through
/// is white in the light theme (at 200 of 255 the text had a contrast of 3.7).
const LABEL: egui::Color32 = egui::Color32::from_rgb(36, 40, 45);

/// What the parts of a scene cover of the view, and what of: where the parts are, how the camera sees them and in which
/// rectangle.
struct Covered {
    places: Vec<Transform>,
    seen: Mat4,
    eye: Vec3,
    away: Option<f32>,
    view: egui::Rect,
    cover: labels::Cover,
    /// How many of the places are in the cover, and the next one on its way, a few places a frame.
    done: usize,
    next: Option<Box<Covered>>,
}

impl Covered {
    fn nothing(view: egui::Rect) -> Self {
        let cover = labels::Cover::new(view);
        Self { places: Vec::new(), seen: Mat4::IDENTITY, eye: Vec3::ZERO, away: None, view, cover, done: 0, next: None }
    }
}

/// How many points of the parts are looked at in a frame, a part's own aside: labels wait a few frames for what moved.
const COVERED: usize = 6000;

/// What the parts of `scene` cover of the view (`labels::Cover`): points spread over each part's box, a cell apart. The
/// `last` stays where nothing has moved, and while the next is being made, `COVERED` points a frame; a view or a machine that
/// has none is looked at whole.
fn covered(
    scene: &Scene,
    view: egui::Rect,
    lens: &Camera,
    seen_from: &GlobalTransform,
    state: &State,
    last: &mut Option<Covered>,
) {
    // The parallel camera sees everything as from the orbit's distance.
    let away = state.overlays.ortho.then_some(state.orbit.distance);
    let seen = lens.clip_from_view() * seen_from.to_matrix().inverse();
    let mut next = last.as_mut().and_then(|l| l.next.take()).filter(|n| n.view == view);
    if next.is_none() {
        let places: Vec<Transform> = scene.parts.iter().map(part_transform).collect();
        if last.as_ref().is_some_and(|l| l.seen == seen && l.view == view && l.away == away && l.places == places) {
            return;
        }
        next = Some(Box::new(Covered { places, seen, away, eye: seen_from.translation(), ..Covered::nothing(view) }));
    }
    let Some(mut job) = next else { return };
    let whole = last.as_ref().is_none_or(|l| l.view != view || l.places.len() != job.places.len());
    let [left, top, ..] = state.view_rect;
    let size = lens.logical_viewport_size().unwrap_or_default();
    cover_more(&mut job, Vec2::new(left, top), size, if whole { usize::MAX } else { COVERED });
    match last {
        Some(last) if job.done < job.places.len() => last.next = Some(job),
        _ => *last = Some(*job),
    }
}

/// Goes on with a cover part by part, until `most` points are looked at, in a view of `size` whose corner is at `corner`.
fn cover_more(job: &mut Covered, corner: Vec2, size: Vec2, most: usize) {
    let (seen, away, mut points) = (job.seen, job.away, 0);
    let tan = std::f32::consts::FRAC_PI_8.tan();
    for place in &job.places[job.done..] {
        if points >= most {
            break;
        }
        job.done += 1;
        let away = away.unwrap_or_else(|| place.translation.distance(job.eye));
        let cells = job.view.height() / (2.0 * tan * away.max(0.1)) / labels::CELL;
        // Along the part's shortest edge three points will do.
        let short = (0..3).fold(0, |s, i| if place.scale[i] < place.scale[s] { i } else { s });
        let counts: [usize; 3] = std::array::from_fn(|i| {
            ((place.scale[i] * cells).ceil() as usize).clamp(1, if i == short { 3 } else { 40 })
        });
        // As `on_screen`, with the camera's matrix taken once for all of the part's points.
        let to_clip = seen * place.to_matrix();
        points += counts.iter().product::<usize>();
        for i in 0..counts.iter().product() {
            let at = [i % counts[0], i / counts[0] % counts[1], i / counts[0] / counts[1]];
            let share = Vec3::from_array(std::array::from_fn(|k| (at[k] as f32 + 0.5) / counts[k] as f32 - 0.5));
            let clip = to_clip * share.extend(1.0);
            let ndc = clip.truncate() / clip.w;
            // Behind the camera, or nearer or farther than it sees.
            if clip.w > 0.0 && (0.0..=1.0).contains(&ndc.z) {
                let at = (Vec2::new(ndc.x, -ndc.y) + 1.0) / 2.0 * size;
                job.cover.mark(egui::pos2(corner.x + at.x, corner.y + at.y));
            }
        }
    }
}

/// How near the pointer has to come to the dot of a label the 3D view had no room for to show it, pixels.
const HIDDEN_LABEL_RADIUS: f32 = 10.0;

/// For checking the window without a person in front of it: with SIM_APP_SCREENSHOT=path set, the app
/// starts the cycle, measures the tuning of the first axis, runs the three analyses (the cycle with its
/// error bands), saves one screenshot a second after they are done (after nine seconds at the earliest) and
/// exits a second later. To get another part of the panel into the picture, one of SIM_APP_SEARCH (how the
/// article numbers start), SIM_APP_PATH and SIM_APP_TRACE (a file each) runs that part in their place, and
/// SIM_APP_SWEEP (a measured frequency response, or nothing) runs the frequency response from 50 to 130 Hz
/// with 1.5 N m and, with a file, its fit. SIM_APP_RATIO (anything) runs the search tab's ratio sweep,
/// SIM_APP_KINEMATICS (a task file) its kinematics comparison, and SIM_APP_MAP (anything) the path tab's move maps. SIM_APP_POINTS runs the cycle alone, for its operating points.
/// SIM_APP_EFFECTS starts the cycle and analyses it, for the effect views; SIM_APP_COMPARE (an effect's name in
/// `[effects]`) runs the effect comparison with it as well. SIM_APP_CONFIG (a file) opens that config
/// file first (a config of another machine switches to it); SIM_APP_MACHINE (a machine's id) switches to that
/// machine before. SIM_APP_SCROLL (pixels) scrolls the right panel down. SIM_APP_OVERLAYS ("xray,forces,planned", any
/// of them, and "load"; "mode" for the mode, "toolview" for the tool view, "compare-<effect>" (its name in
/// `[effects]`) for the run with that effect switched, "trail-speed" or "trail-error" for the travelled path's colour
/// and "tube" for the deviation tube; "triad", "grid", "travel" and "ortho" for the view's aids, "frames" for the frame times) switches on what the 3D
/// view draws besides the parts, "turntable" the presentation; SIM_APP_QUALITY (low, medium or high) is its quality, and
/// SIM_APP_FRAMES (a number, at most `frames::KEPT`) prints how long that many frames took and what for, in a table (`frames::text`), not held to
/// the screen's rate; with a second number ("600,60") again so many simulated seconds later.
/// SIM_APP_VIEW_ONLY (anything) runs the cycle and no analysis; with SIM_APP_SOON (anything) the picture is taken after 60
/// frames, not 540. SIM_APP_EXAGGERATION (a factor) draws
/// the deflections larger, and SIM_APP_VIEW ("yaw,pitch" in degrees) turns the camera and frames the machine.
/// SIM_APP_ZOOM (a factor) goes that much nearer, to the part of SIM_APP_PART where one is given.
/// SIM_APP_CHECK (a check's name, e.g. "motor-peak") opens that check in the tools panel; SIM_APP_TAB (cycle, effects,
/// search, path, trace, sweep, tuning, runs (with the runs in the bottom panel) or views) opens that tab of it,
/// SIM_APP_SETUP (motion, effects, parameters or config) that of the setup panel, SIM_APP_SEGMENT (a number from 1)
/// that segment of the cycle under its bars, SIM_APP_SIZE ("1280x720") sizes the
/// window,
/// SIM_APP_SIMPLE shows the simple mode in place of the panels, with what its words ask for (below).
/// SIM_APP_THEME=light shows the light theme, and SIM_APP_WORKSPACE_Z (in the third axis's unit) sets
/// the height of the workspace map in the path tab. SIM_APP_PART (a part's id,
/// e.g. "motor", or "motor,1" for the second of them) picks that part as a click would. SIM_APP_SCRUB (seconds)
/// scrubs the timeline that far back from the newest scene, just before the screenshot. SIM_APP_RECORD (seconds)
/// records the view for that long from the start, as the Record button does, and the app exits only once its video
/// is made (or its frames are left).
fn developer_hooks(
    mut state: ResMut<State>,
    mut commands: Commands,
    mut exit: MessageWriter<AppExit>,
    mut record_for: Local<Option<f64>>,
    mut window: Single<&mut Window, With<PrimaryWindow>>,
    mut times: ResMut<frames::FrameTimes>,
    mut measured: Local<usize>,
    mut told: Local<Option<f64>>,
    pictures: Query<(), With<Screenshot>>,
    programs: Res<stage::Programs>,
) {
    let Ok(path) = std::env::var("SIM_APP_SCREENSHOT") else { return };
    state.frame += 1;
    if let (Some(limit), Some(recording)) = (*record_for, &state.recording)
        && recording.seconds() >= limit
    {
        set_recording(&mut state, false);
    }
    // What the hook sets up is done before the next frame, each on the one before.
    let marked = set_window(Mark::No);
    match state.frame {
        30 => {
            let asked = |name: &str| std::env::var(name).ok();
            *record_for = asked("SIM_APP_RECORD").and_then(|s| s.parse().ok());
            if record_for.is_some() {
                set_recording(&mut state, true);
            }
            if let Some(entry) = asked("SIM_APP_MACHINE").and_then(|id| MACHINES.iter().copied().find(|m| m.id == id)) {
                switch_machine(&mut state, entry);
            }
            if let Some(file) = asked("SIM_APP_CONFIG") {
                open_file(&mut state, &file);
            }
            state.scroll = asked("SIM_APP_SCROLL").and_then(|pixels| pixels.parse().ok());
            // The 3D view's switches, as words ("xray,forces,planned"), a deflection factor and a view preset.
            let overlays = asked("SIM_APP_OVERLAYS").unwrap_or_default();
            let words: Vec<&str> = overlays.split(',').collect();
            let has = |word: &str| words.contains(&word);
            let trail = if has("trail-speed") {
                ui::TrailColor::Speed
            } else if has("trail-error") {
                ui::TrailColor::FollowingError
            } else {
                ui::TrailColor::Plain
            };
            state.overlays = ui::Overlays {
                xray: has("xray"),
                forces: has("forces"),
                planned: has("planned"),
                load: has("load"),
                mode: has("mode"),
                trail,
                tube: has("tube"),
                tool_view: has("toolview"),
                engagement: has("engagement"),
                axial: has("axial"),
                ability: sim_components::ability::Quantity::ALL.into_iter().find(|q| has(q.key())),
                controls: has("controls"),
                triad: has("triad"),
                grid: has("grid"),
                travel: has("travel"),
                ortho: has("ortho"),
                frames: has("frames"),
                turntable: has("turntable"),
                around: hall::Surroundings::named(&overlays),
                steady: state.overlays.steady,
                quality: asked("SIM_APP_QUALITY")
                    .and_then(|id| Quality::from_id(&id))
                    .unwrap_or(state.overlays.quality),
                ..Default::default()
            };
            if let Some(effect) = words.iter().find_map(|w| w.strip_prefix("compare-")) {
                start_ghost(&mut state, Other::Effect(format!("effects.{effect}")));
            }
            if let Some(factor) = asked("SIM_APP_EXAGGERATION").and_then(|f| f.parse().ok()) {
                state.model.set_exaggeration(factor);
            }
            // A check to open in the tools panel, as the top bar's gauge would (its name, e.g. "motor-peak").
            if let Some(check) = asked("SIM_APP_CHECK") {
                state.panels = ui::PanelState { tools: ui::ToolTab::Cycle, check: Some(check.leak()), ..state.panels };
            }
            let tabs = [
                ("cycle", ui::ToolTab::Cycle),
                ("effects", ui::ToolTab::EffectViews),
                ("search", ui::ToolTab::Search),
                ("design", ui::ToolTab::Design),
                ("project", ui::ToolTab::Project),
                ("commissioning", ui::ToolTab::Practice),
                ("cad", ui::ToolTab::Cad),
                ("path", ui::ToolTab::Path),
                ("trace", ui::ToolTab::Trace),
                ("sweep", ui::ToolTab::Sweep),
                ("tuning", ui::ToolTab::Tuning),
                ("runs", ui::ToolTab::Runs),
                ("views", ui::ToolTab::Views),
            ];
            if let Some((_, tab)) =
                asked("SIM_APP_TAB").and_then(|name| tabs.into_iter().find(|(word, _)| *word == name))
            {
                // The runs tab with the runs in the bottom panel.
                (state.panels.tools, state.panels.runs_view) = (tab, tab == ui::ToolTab::Runs);
            }
            let setups = [
                ("motion", ui::SetupTab::Motion),
                ("effects", ui::SetupTab::Effects),
                ("parameters", ui::SetupTab::Parameters),
                ("config", ui::SetupTab::Config),
            ];
            if let Some((_, tab)) =
                asked("SIM_APP_SETUP").and_then(|name| setups.into_iter().find(|(word, _)| *word == name))
            {
                state.panels.setup = tab;
            }
            state.panels.segment = asked("SIM_APP_SEGMENT").and_then(|n| n.parse::<usize>().ok()?.checked_sub(1));
            state.panels.light = asked("SIM_APP_THEME").is_some_and(|theme| theme == "light");
            state.themed = false;
            // SIM_APP_SIMPLE: the simple mode, as words: "start" (its cycle is run and judged), "fix" (and then made to
            // work), "hint-1" to "hint-4", "cards-0" to "cards-4" (a group's machine cards), "break-0"... (a fault put
            // in), "dial-0=2.5" (a slider's place and value).
            if let Some(words) = asked("SIM_APP_SIMPLE") {
                (state.panels.simple, state.panels.look.hint) = (true, None);
                state.fit = true;
                state.model.show_simple(true);
                state.model.refresh_simple();
                for word in words.split(',') {
                    let number = |prefix: &str| word.strip_prefix(prefix).and_then(|n| n.parse::<usize>().ok());
                    state.panels.look.hint = number("hint-").map(|i| i - 1).or(state.panels.look.hint);
                    state.panels.look.group = number("cards-").or(state.panels.look.group);
                    if let Some(i) = number("break-") {
                        state.model.set_broken(i, true);
                    }
                    if let Some((i, value)) = word.strip_prefix("dial-").and_then(|w| w.split_once('='))
                        && let (Ok(i), Ok(value)) = (i.parse(), value.parse())
                    {
                        state.model.set_dial(i, value);
                    }
                    state.model.refresh_simple();
                }
                if words.contains("start") {
                    state.model.start_simple();
                    show_opened(&mut state);
                }
                if words.contains("fix") {
                    state.model.make_it_work();
                }
                set_window(marked);
                return;
            }
            if let Some(height) = asked("SIM_APP_WORKSPACE_Z").and_then(|z| z.parse().ok()) {
                state.model.inputs.workspace_z = Some(height);
            }
            // The workspace map by acceleration; the path coloured by a quantity (path-error, tracking-error, speed,
            // utilisation-<motor's place> or belt-tension) and read out at a sample; the mode list found and its mode
            // shown (its place, from 0); the bands over the cycle's traces run.
            if asked("SIM_APP_WORKSPACE_BY").is_some_and(|by| by == "acceleration") {
                state.model.inputs.workspace_by = sim_app::insight::WorkspaceColour::Acceleration;
            }
            use sim_app::insight::PathQuantity;
            state.model.inputs.path_colour = asked("SIM_APP_PATH_COLOUR").and_then(|word| match word.as_str() {
                "path-error" => Some(PathQuantity::PathError),
                "tracking-error" => Some(PathQuantity::TrackingError),
                "speed" => Some(PathQuantity::Speed),
                "belt-tension" => Some(PathQuantity::BeltTension),
                other => other.strip_prefix("utilisation-")?.parse().ok().map(PathQuantity::Utilisation),
            });
            state.model.inputs.path_probe = asked("SIM_APP_PATH_PROBE").and_then(|i| i.parse().ok());
            if let Some(mode) = asked("SIM_APP_MODE").and_then(|i| i.parse::<usize>().ok()) {
                state.model.find_modes();
                state.model.pick_mode(Some(mode));
                state.overlays.mode = true;
            }
            if asked("SIM_APP_BANDS").is_some() {
                state.model.inputs.bands = true;
                state.model.trace_bands();
            }
            if let Some(part) = asked("SIM_APP_PART") {
                let (id, nth) =
                    part.split_once(',').map_or((part.as_str(), 0), |(id, nth)| (id, nth.parse().unwrap_or(0)));
                state.panels.part = Some((id.to_string().leak(), nth));
            }
            if let Some([yaw, pitch]) = asked("SIM_APP_VIEW").and_then(|v| {
                v.split_once(',').and_then(|(a, b)| Some([a.parse::<f32>().ok()?, b.parse::<f32>().ok()?]))
            }) {
                (state.orbit.yaw, state.orbit.pitch) = (yaw.to_radians(), pitch.to_radians());
                state.fit = true;
            }
            // The parameter panel with "path = value" typed in its field and applied.
            if let Some(assignment) = asked("SIM_APP_SET") {
                state.panels.setup = ui::SetupTab::Parameters;
                state.model.set_value(&assignment);
                state.model.inputs.assignment = assignment;
            }
            let model = &mut state.model;
            let inputs = &mut model.inputs;
            let parts = [
                (asked("SIM_APP_SEARCH"), &mut inputs.series, Analysis::Search),
                (asked("SIM_APP_PATH"), &mut inputs.path_file, Analysis::Path),
                (asked("SIM_APP_TRACE"), &mut inputs.trace_file, Analysis::Trace),
            ];
            let mut kinds = Vec::new();
            for (value, field, kind) in parts {
                if let Some(value) = value {
                    *field = value;
                    kinds.push(kind);
                }
            }
            if let Some(file) = asked("SIM_APP_SWEEP") {
                (inputs.sweep_from, inputs.sweep_to, inputs.sweep_count, inputs.sweep_amplitude) =
                    (50.0, 130.0, 30, 1.5);
                kinds.push(Analysis::Sweep);
                if !file.is_empty() {
                    inputs.sweep_file = file;
                    kinds.push(Analysis::SweepFit);
                }
            }
            if asked("SIM_APP_POINTS").is_some() {
                kinds.push(Analysis::Cycle);
            }
            // The search tab's ratio sweep and kinematics comparison (of a task file), the path tab's move maps.
            let mut views = Vec::new();
            if asked("SIM_APP_RATIO").is_some() {
                views.push(ViewJob::Sweep);
            }
            if let Some(file) = asked("SIM_APP_KINEMATICS") {
                model.inputs.search.task_file = file;
                views.push(ViewJob::Kinematics);
            }
            if asked("SIM_APP_MAP").is_some() {
                views.push(ViewJob::Map);
            }
            for kind in views.iter().copied() {
                model.views.start(kind, model.entry, &model.config, &model.inputs);
            }
            // The effect views: their live parts need the machine moving.
            let mut cycle = false;
            if asked("SIM_APP_EFFECTS").is_some() {
                model.command(sim_components::Command::StartCycle);
                cycle = true;
                kinds.push(Analysis::Cycle);
            }
            if let Some(effect) = asked("SIM_APP_COMPARE") {
                model.inputs.compare_effect = effect;
                kinds.push(Analysis::Compare);
            }
            // The machine running and nothing else.
            let bare = asked("SIM_APP_VIEW_ONLY").is_some();
            if bare {
                model.command(sim_components::Command::StartCycle);
                cycle = true;
            }
            if kinds.is_empty() && views.is_empty() && !bare {
                model.command(sim_components::Command::StartCycle);
                cycle = true;
                model.run_tuning(0);
                model.inputs.bands = true;
                kinds = vec![Analysis::Cycle, Analysis::Sensitivity, Analysis::Optimise];
            }
            kinds.into_iter().for_each(|kind| model.run_analysis(kind));
            // The compared run starts the cycle with the machine.
            if let (Some(ghost), true) = (&mut state.ghost, cycle) {
                ghost.command(Command::StartCycle);
            }
        }
        // Its first pictures are empty until the card's programs are made.
        60 if std::env::var_os("SIM_APP_SOON").is_some() && !programs.ready() => state.frame -= 1,
        // Soon, where a frame takes a second and nothing is being worked out.
        60 if std::env::var_os("SIM_APP_SOON").is_some() => state.frame = 539,
        // Nearer, to the picked part where there is one, in time for the camera to have come to rest.
        440 => {
            if let Some(factor) = std::env::var("SIM_APP_ZOOM").ok().and_then(|z| z.parse::<f32>().ok()) {
                let scene = &state.drawn;
                let place = state.panels.part.and_then(|(id, nth)| scene.parts.iter().filter(|p| p.id == id).nth(nth));
                if let Some(place) = place.map(|p| to_bevy(p.pos)) {
                    state.orbit.target = place;
                }
                state.orbit.distance /= factor.max(0.1);
                state.panels.part = None;
            }
        }
        // Wait here until the background jobs have answered. The second after that is for the tables' new
        // letters: they reach the picture a frame after they are first drawn.
        480 if state.model.tuning_running()
            || state.model.catching_up().is_some()
            || state.model.analysis_running()
            || state.model.job_progress(JobRef::Fix).is_some() =>
        {
            state.frame -= 1;
        }
        499 => {
            let asked = std::env::var("SIM_APP_FRAMES").unwrap_or_default();
            let (wanted, later) = asked.split_once(',').unwrap_or((&asked, "0"));
            let wanted = wanted.parse::<usize>().unwrap_or(0).min(frames::KEPT);
            let (now, later) = (state.model.scene.time, later.parse::<f64>().unwrap_or(0.0));
            if *measured == 0 {
                // Not held to the screen's rate.
                window.present_mode = if wanted > 0 { PresentMode::AutoNoVsync } else { window.present_mode };
            }
            *measured += 1;
            // The first are of the switch.
            if *measured == 30 {
                times.clear();
            }
            if told.is_some_and(|at| now < at + later) {
                times.clear();
                state.frame -= 1;
            } else if wanted > 0 && (*measured <= 30 || times.len() < wanted) {
                state.frame -= 1;
            } else if wanted > 0 {
                let tr = |key: &str| state.model.tr.tr(key).to_string();
                let quality = tr(&format!("ui-view-quality-{}", state.overlays.quality.id()));
                println!("{}", frames::text(&times, &format!("{}: {quality}", tr("ui-view-frames")), &tr));
                if later > 0.0 && told.is_none() {
                    *told = Some(now);
                    state.frame -= 1;
                }
            }
        }
        500 => {
            if let Some(back) = std::env::var("SIM_APP_SCRUB").ok().and_then(|s| s.parse::<f64>().ok())
                && let Some((last, _)) = state.recorded.back()
            {
                let timeline = ui::Timeline { time: Some(last - back), playing: false, ..state.timeline };
                set_timeline(&mut state, timeline);
            }
        }
        540 => {
            commands.spawn(Screenshot::primary_window()).observe(save_to_disk(path));
        }
        // A slow renderer needs longer for the picture than the frames up to here; it is gone once it is saved.
        599 if state.recording.is_some() || !state.encodings.is_empty() || !pictures.is_empty() => state.frame -= 1,
        600 => {
            exit.write(AppExit::Success);
        }
        _ => {}
    }
    set_window(marked);
}
