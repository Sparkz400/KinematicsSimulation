//! The window driven by synthetic input: the app as `main` builds it, without a screen or graphics card (Bevy without
//! winit and without a renderer, so these run in CI as anywhere), fed the input messages winit would send, its panels'
//! widgets found by their labels in egui's accessibility tree.

use super::*;
use bevy::input::ButtonState;
use bevy::input::keyboard::{Key, KeyboardInput};
use bevy::input::mouse::{MouseButtonInput, MouseMotion, MouseScrollUnit, MouseWheel};
use bevy::render::RenderPlugin;
use bevy::render::settings::WgpuSettings;
use bevy::window::{CursorMoved, WindowEvent, WindowResized, WindowResolution};
use bevy::winit::WinitPlugin;
use bevy_egui::{EguiContext, EguiOutput};
use egui::accesskit::{Node, Role};

mod cad_parts;
mod export;
mod look_into;
mod usability;

/// What was copied: caught before it reaches the clipboard, which is the user's.
#[derive(Resource, Default)]
struct Copied(Vec<String>);

fn catch_copies(mut contexts: Query<&mut bevy_egui::EguiFullOutput>, mut copied: ResMut<Copied>) {
    for mut output in contexts.iter_mut() {
        let Some(output) = &mut output.0 else { continue };
        output.platform_output.commands.retain(|command| match command {
            egui::OutputCommand::CopyText(text) => {
                copied.0.push(text.clone());
                false
            }
            _ => true,
        });
    }
}

struct Driver {
    app: App,
    window: Entity,
    cursor: Vec2,
    /// The most the window's thread has worked for one frame or one click (`worked_ms`), ms.
    longest_ms: f64,
}

/// How long this thread has worked, ms: its time on a processor, which a loaded machine does not lengthen as it does the
/// time gone by.
fn worked_ms() -> f64 {
    #[cfg(windows)]
    {
        #[link(name = "kernel32")]
        unsafe extern "system" {
            fn GetCurrentThread() -> *mut std::ffi::c_void;
            fn GetThreadTimes(of: *mut std::ffi::c_void, a: *mut u64, b: *mut u64, c: *mut u64, d: *mut u64) -> i32;
        }
        let (mut started, mut ended, mut system, mut own) = (0, 0, 0, 0);
        // SAFETY: the handle is this thread's own and always valid; the four times are written to locals of their size.
        unsafe { GetThreadTimes(GetCurrentThread(), &mut started, &mut ended, &mut system, &mut own) };
        (system + own) as f64 / 1e4
    }
    #[cfg(target_os = "linux")]
    {
        unsafe extern "C" {
            fn clock_gettime(clock: i32, at: *mut [i64; 2]) -> i32;
        }
        let mut at = [0; 2];
        // SAFETY: 3 is CLOCK_THREAD_CPUTIME_ID; seconds and nanoseconds are written to a local of their size.
        unsafe { clock_gettime(3, &mut at) };
        at[0] as f64 * 1e3 + at[1] as f64 / 1e6
    }
    #[cfg(not(any(windows, target_os = "linux")))]
    {
        static START: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
        START.get_or_init(std::time::Instant::now).elapsed().as_secs_f64() * 1e3
    }
}

/// A widget as the accessibility tree has it: role, label, value, rectangle in logical pixels, ticked, and the nodes
/// it is inside, outermost first (which panel or area it belongs to).
#[derive(Debug, Clone)]
struct Widget {
    role: Role,
    label: String,
    value: String,
    rect: egui::Rect,
    toggled: Option<bool>,
    within: Vec<egui::accesskit::NodeId>,
}

impl Driver {
    fn new() -> Self {
        Self::of(MACHINES[0], "en")
    }

    fn of(entry: &'static sim_core::MachineEntry, lang: &'static str) -> Self {
        let model = Model::new(entry, lang);
        let window = Window { resolution: (1600u32, 900u32).into(), ..default() };
        let mut app = App::new();
        app.add_plugins(
            DefaultPlugins
                .build()
                .disable::<WinitPlugin>()
                // bevy_egui warns every frame that the window has no winit window behind it.
                .disable::<bevy::log::LogPlugin>()
                .set(RenderPlugin { render_creation: WgpuSettings { backends: None, ..default() }.into(), ..default() })
                // As in `main`: the close request is `on_close_request`'s to answer.
                .set(WindowPlugin { primary_window: Some(window), close_when_requested: false, ..default() }),
        );
        add_app(&mut app, model);
        use bevy_egui::EguiPostUpdateSet::{EndPass, ProcessOutput};
        app.init_resource::<Copied>().add_systems(PostUpdate, catch_copies.after(EndPass).before(ProcessOutput));
        // A frame is 16 ms of the clock egui goes by, however long it took: a click, a drag, a tooltip's delay and an
        // animation take the same frames on a busy machine as on an idle one. (By the wall clock a press and its
        // release a frame apart could be over 0.8 s apart there, and egui then saw no click.)
        app.insert_resource(bevy::time::TimeUpdateStrategy::ManualDuration(std::time::Duration::from_millis(16)));
        app.finish();
        app.cleanup();
        let window = app.world_mut().query_filtered::<Entity, With<PrimaryWindow>>().single(app.world()).unwrap();
        let mut driver = Self { app, window, cursor: Vec2::new(-1.0, -1.0), longest_ms: 0.0 };
        driver.frames(2);
        for mut context in driver.app.world_mut().query::<&mut EguiContext>().iter_mut(driver.app.world_mut()) {
            context.get_mut().enable_accesskit();
        }
        driver.frames(2);
        driver.wait("the machine's first scene, framed", |d| d.state().bounds.is_some() && !d.state().fit);
        driver.settle();
        driver
    }

    fn frames(&mut self, n: usize) {
        for _ in 0..n {
            self.update();
        }
    }

    /// A frame, as the window's thread draws it: nothing long may be done in it (`sim_components::analysis::heavy`
    /// panics).
    fn update(&mut self) {
        self.on_window(|d| d.app.update());
    }

    /// What the window's own code does, on its thread.
    fn on_window<T>(&mut self, work: impl FnOnce(&mut Self) -> T) -> T {
        let (before, start) = (set_window(Mark::Guarded), worked_ms());
        let done = work(self);
        self.longest_ms = self.longest_ms.max(worked_ms() - start);
        set_window(before);
        done
    }

    /// The one way to wait for the app: frames until `look` finds what it looks for, for up to `PATIENCE` of wall-clock
    /// time; failing with `what` and what it last saw. The session, the jobs and a tab's first layout run at their own
    /// pace, which on a loaded machine is many frames.
    fn eventually<T>(&mut self, what: &str, look: impl FnMut(&mut Self) -> Result<T, String>) -> T {
        self.eventually_within(PATIENCE, what, look)
    }

    /// `eventually` with another bound: an analysis's result, computed while others run, takes minutes on a loaded
    /// machine.
    fn eventually_within<T>(
        &mut self,
        patience: std::time::Duration,
        what: &str,
        mut look: impl FnMut(&mut Self) -> Result<T, String>,
    ) -> T {
        let start = std::time::Instant::now();
        loop {
            match look(self) {
                Ok(found) => return found,
                Err(seen) if start.elapsed() > patience => panic!("{what}: not within {patience:?}; last seen: {seen}"),
                Err(_) => {
                    self.update();
                    std::thread::sleep(std::time::Duration::from_millis(2));
                }
            }
        }
    }

    /// `eventually` for a condition on the app.
    fn wait(&mut self, what: &str, done: impl Fn(&Self) -> bool) {
        self.eventually(what, |d| if done(d) { Ok(()) } else { Err(String::new()) });
    }

    /// `wait` for an analysis's result, up to `RESULT_PATIENCE`.
    fn wait_result(&mut self, what: &str, done: impl Fn(&Self) -> bool) {
        let analyses = |d: &Self| format!("analyses running: {}", d.state().model.analysis_running());
        self.eventually_within(RESULT_PATIENCE, what, |d| if done(d) { Ok(()) } else { Err(analyses(d)) });
    }

    /// Until the panels' controls stand still: the same controls at the same places two frames running (a tab's rows
    /// that wrap are laid out from the frame before, a group opens with an animation), and nothing they show still being
    /// worked out in the background, which moves them when it comes.
    fn settle(&mut self) {
        let controls = |d: &mut Self| -> Vec<(Role, String, [i32; 4])> {
            let interactive = |r: Role| {
                matches!(
                    r,
                    Role::Button
                        | Role::CheckBox
                        | Role::RadioButton
                        | Role::ComboBox
                        | Role::SpinButton
                        | Role::TextInput
                        | Role::Slider
                )
            };
            let mut found: Vec<_> = d
                .widgets()
                .into_iter()
                .filter(|w| interactive(w.role))
                .map(|w| (w.role, w.label, [w.rect.min.x, w.rect.min.y, w.rect.max.x, w.rect.max.y].map(|v| v as i32)))
                .collect();
            found.sort_by(|a, b| format!("{a:?}").cmp(&format!("{b:?}")));
            found
        };
        let mut last = controls(self);
        self.eventually("the panels standing still", |d| {
            let now = controls(d);
            let caught_up = d.state().model.catching_up().is_none();
            let still = now == last && !now.is_empty() && caught_up;
            last = now;
            if still { Ok(()) } else { Err(format!("{} controls moving, caught up: {caught_up}", last.len())) }
        });
    }

    /// Until the 3D camera stands still, framed.
    fn camera_still(&mut self) {
        let mut last = camera(self);
        self.eventually("the camera standing still", |d| {
            d.frames(1);
            let now = camera(d);
            let still = now == last && !d.state().fit;
            last = now;
            if still { Ok(()) } else { Err(format!("{now:?}")) }
        });
    }

    /// Where a point of the scene is seen in the window, once the camera has arrived.
    fn on_screen(&mut self, point: Vec3) -> Vec2 {
        self.camera_still();
        self.frames(1);
        let [left, top, ..] = self.state().view_rect;
        let world = self.app.world_mut();
        let (camera, transform) =
            world.query_filtered::<(&Camera, &GlobalTransform), With<WorldCamera>>().single(world).unwrap();
        camera.world_to_viewport(transform, point).expect("on screen") + Vec2::new(left, top)
    }

    fn state(&self) -> &State {
        self.app.world().resource::<State>()
    }

    fn state_mut(&mut self) -> Mut<'_, State> {
        self.app.world_mut().resource_mut::<State>()
    }

    fn send<M: bevy::ecs::message::Message>(&mut self, message: M) {
        self.app.world_mut().write_message(message);
    }

    /// The pointer to `to` (logical pixels), as winit reports a move: the window's cursor, the move for egui and
    /// the motion for the camera.
    fn move_to(&mut self, to: Vec2) {
        let delta = to - self.cursor;
        self.cursor = to;
        let window = self.window;
        self.app.world_mut().get_mut::<Window>(window).unwrap().set_cursor_position(Some(to));
        let moved = CursorMoved { window, position: to, delta: Some(delta) };
        self.send(WindowEvent::CursorMoved(moved.clone()));
        self.send(moved);
        self.send(MouseMotion { delta });
        self.frames(1);
    }

    fn button(&mut self, button: MouseButton, state: ButtonState) {
        let input = MouseButtonInput { button, state, window: self.window };
        self.send(WindowEvent::MouseButtonInput(input));
        self.send(input);
        self.frames(1);
    }

    fn click_at(&mut self, at: Vec2) {
        self.move_to(at);
        // Settled under the pointer, as a hand would be: a tooltip of the widget left goes.
        self.frames(2);
        self.button(MouseButton::Left, ButtonState::Pressed);
        self.button(MouseButton::Left, ButtonState::Released);
        self.frames(1);
    }

    /// A drag with `button` from `from` by `by`, in `steps` moves.
    fn drag(&mut self, button: MouseButton, from: Vec2, by: Vec2, steps: usize) {
        self.move_to(from);
        self.button(button, ButtonState::Pressed);
        for i in 1..=steps {
            self.move_to(from + by * i as f32 / steps as f32);
        }
        self.button(button, ButtonState::Released);
    }

    fn wheel(&mut self, y: f32, unit: MouseScrollUnit) {
        let wheel = MouseWheel { unit, x: 0.0, y, window: self.window, phase: bevy::input::touch::TouchPhase::Moved };
        self.send(WindowEvent::MouseWheel(wheel));
        self.send(wheel);
        self.frames(1);
    }

    fn key(&mut self, code: KeyCode, logical: Key) {
        for state in [ButtonState::Pressed, ButtonState::Released] {
            let text = match (&logical, state) {
                (Key::Character(c), ButtonState::Pressed) => Some(c.clone()),
                _ => None,
            };
            let input = KeyboardInput {
                key_code: code,
                logical_key: logical.clone(),
                state,
                text,
                repeat: false,
                window: self.window,
            };
            self.send(WindowEvent::KeyboardInput(input.clone()));
            self.send(input);
            self.frames(1);
        }
    }

    /// Text typed key by key, as a keyboard sends it.
    fn type_text(&mut self, text: &str) {
        for c in text.chars() {
            let code = match c {
                ' ' => KeyCode::Space,
                c if c.is_ascii_digit() => KeyCode::Digit0,
                _ => KeyCode::KeyA,
            };
            let logical = if c == ' ' { Key::Space } else { Key::Character(c.to_string().into()) };
            self.key(code, logical);
        }
    }

    fn resize(&mut self, width: f32, height: f32) {
        let window = self.window;
        self.app.world_mut().get_mut::<Window>(window).unwrap().resolution =
            WindowResolution::new(width as u32, height as u32);
        // What winit reports after resizing, which the cameras and egui go by.
        let resized = WindowResized { window, width, height };
        self.send(WindowEvent::WindowResized(resized.clone()));
        self.send(resized);
        self.frames(1);
    }

    /// The widgets egui drew last frame.
    fn widgets(&mut self) -> Vec<Widget> {
        // A frame first: what a click did is applied after the panels are drawn, so the frame it was in shows the
        // panels from before it.
        self.frames(1);
        let mut outputs = self.app.world_mut().query_filtered::<&EguiOutput, With<PrimaryEguiContext>>();
        let output = outputs.single(self.app.world()).expect("an egui context");
        let Some(update) = &output.platform_output.accesskit_update else { return Vec::new() };
        let parents: std::collections::HashMap<_, _> =
            update.nodes.iter().flat_map(|(id, node)| node.children().iter().map(move |child| (*child, *id))).collect();
        let within = |mut id| {
            let mut chain = Vec::new();
            while let Some(parent) = parents.get(&id) {
                chain.push(*parent);
                id = *parent;
            }
            chain.reverse();
            chain
        };
        update.nodes.iter().map(|(id, node)| widget(node, within(*id))).collect()
    }

    /// The widget of role `role` labelled `label`, once the panels show it; fails naming what there was.
    fn find(&mut self, role: Role, label: &str) -> Widget {
        self.find_where(&format!("{role:?} \"{label}\""), |w| w.role == role && w.label == label)
    }

    /// The first widget for which `pick` holds, once the panels show one.
    fn find_where(&mut self, what: &str, pick: impl Fn(&Widget) -> bool) -> Widget {
        self.eventually(what, |d| {
            let widgets = d.widgets();
            widgets.iter().find(|w| pick(w)).cloned().ok_or_else(|| {
                let named: Vec<_> =
                    widgets.iter().filter(|w| !w.label.is_empty()).map(|w| (w.role, &w.label)).collect();
                format!("{named:?}")
            })
        })
    }

    /// The first widget of `role` in `region`, top to bottom, left to right, once there is one.
    fn first_in(&mut self, region: usize, role: Role) -> Widget {
        self.eventually(&format!("a {role:?} in region {region}"), |d| {
            d.in_region(region, role).into_iter().next().ok_or_else(|| "none".to_string())
        })
    }

    fn has(&mut self, role: Role, label: &str) -> bool {
        self.widgets().iter().any(|w| w.role == role && w.label == label)
    }

    /// Clicks the widget found by `find`.
    fn click(&mut self, role: Role, label: &str) {
        let at = self.find(role, label).rect.center();
        self.click_at(Vec2::new(at.x, at.y));
    }

    fn tr(&self, key: &str) -> String {
        self.state().model.tr.tr(key).to_string()
    }

    fn button_of(&mut self, key: &str) {
        let label = self.tr(key);
        self.click(Role::Button, &label);
    }

    /// Somewhere in the 3D view, clear of the controls floating on it: right of its middle, a little down.
    fn in_view(&self) -> Vec2 {
        let [left, top, right, bottom] = self.state().view_rect;
        Vec2::new(left + (right - left) * 0.7, top + (bottom - top) * 0.55)
    }

    /// A key held (`true`) or let go, as for a modifier.
    fn hold(&mut self, code: KeyCode, logical: Key, down: bool) {
        let state = if down { ButtonState::Pressed } else { ButtonState::Released };
        let input = KeyboardInput {
            key_code: code,
            logical_key: logical,
            state,
            text: None,
            repeat: false,
            window: self.window,
        };
        self.send(WindowEvent::KeyboardInput(input.clone()));
        self.send(input);
        self.frames(1);
    }

    /// A click into the field at `rect`, all of its text selected (Ctrl+A) and `text` typed over it.
    fn type_into(&mut self, rect: egui::Rect, text: &str) {
        self.click_at(Vec2::new(rect.center().x, rect.center().y));
        self.hold(CTRL.0, CTRL.1, true);
        self.key(KeyCode::KeyA, Key::Character("a".into()));
        self.hold(CTRL.0, CTRL.1, false);
        self.type_text(text);
    }

    fn enter(&mut self) {
        self.key(KeyCode::Enter, Key::Enter);
    }

    /// The panels as `view_rect` leaves them: top bar, setup, tools, scopes, and the view between them.
    fn regions(&self) -> [egui::Rect; 5] {
        let [left, top, right, bottom] = self.state().view_rect;
        let window = self.app.world().get::<Window>(self.window).unwrap();
        let (width, height) = (window.width(), window.height());
        let r = |x0: f32, y0: f32, x1: f32, y1: f32| egui::Rect::from_min_max(egui::pos2(x0, y0), egui::pos2(x1, y1));
        [
            r(0.0, 0.0, width, top),
            r(0.0, top, left, bottom),
            r(right, top, width, bottom),
            r(0.0, bottom, width, height),
            r(left, top, right, bottom),
        ]
    }

    /// The widgets of `role` wholly inside `region` (`regions`), top to bottom, left to right.
    fn in_region(&mut self, region: usize, role: Role) -> Vec<Widget> {
        let area = self.regions()[region];
        let mut found: Vec<_> =
            self.widgets().into_iter().filter(|w| w.role == role && area.contains_rect(w.rect)).collect();
        found.sort_by(|a, b| (a.rect.top(), a.rect.left()).partial_cmp(&(b.rect.top(), b.rect.left())).unwrap());
        found
    }

    /// Opens a tab of the setup or tools panel by its label's key: until it shows as open, and its controls stand
    /// still.
    fn tab(&mut self, key: &str) {
        let label = self.tr(key);
        // The bottom panel has a "Runs" of its own.
        let bottom = self.regions()[3];
        let is_tab = |w: &Widget| {
            w.role == Role::Button && w.label == label && w.toggled.is_some() && !bottom.contains_rect(w.rect)
        };
        let tab = self.find_where(&format!("the tab {label}"), is_tab);
        if tab.toggled != Some(true) {
            let at = tab.rect.center();
            self.click_at(Vec2::new(at.x, at.y));
            self.find_where(&format!("the tab {label} open"), |w| is_tab(w) && w.toggled == Some(true));
        }
        self.settle();
    }

    fn messages(&self) -> Vec<&'static str> {
        self.state().model.messages.iter().map(|(key, _)| *key).collect()
    }
}

/// The key of the shortcuts: Ctrl, and Command on macOS, as egui has it (`Modifiers::COMMAND`).
const CTRL: (KeyCode, Key) =
    if cfg!(target_os = "macos") { (KeyCode::SuperLeft, Key::Super) } else { (KeyCode::ControlLeft, Key::Control) };

/// How long a wait for the app may take: generous, for a loaded CI runner.
const PATIENCE: std::time::Duration = std::time::Duration::from_secs(60);
/// How long an analysis's result may take: the cycle's, while the sensitivity, the optimiser, the sweep, the tuning
/// and the search run beside it, took over 60 s with the machine loaded. The app's workers give way to everything else
/// (`threads`): beside three other tests on a runner's four processors "why" took 531 s and then over 600 s, 93 s before.
const RESULT_PATIENCE: std::time::Duration = std::time::Duration::from_secs(1800);

const SETUP: usize = 1;
const TOOLS: usize = 2;
const TOP: usize = 0;

fn widget(node: &Node, within: Vec<egui::accesskit::NodeId>) -> Widget {
    let rect = node.bounds().map_or(egui::Rect::NOTHING, |b| {
        egui::Rect::from_min_max(egui::pos2(b.x0 as f32, b.y0 as f32), egui::pos2(b.x1 as f32, b.y1 as f32))
    });
    Widget {
        role: node.role(),
        label: node.label().unwrap_or_default().to_string(),
        value: node.value().unwrap_or_default().to_string(),
        rect,
        toggled: node.toggled().map(|t| t == egui::accesskit::Toggled::True),
        within,
    }
}

/// The 3D camera's place and turn.
fn camera(d: &mut Driver) -> Transform {
    *d.app.world_mut().query_filtered::<&Transform, With<WorldCamera>>().single(d.app.world()).unwrap()
}

/// The corners of the machine's parts (`State::outline`) that the camera does not see: outside Bevy's default field of view (45 degrees
/// up and down, the view's width across) or behind it. Worked out here from the camera's transform alone.
fn corners_out_of_sight(d: &mut Driver) -> Vec<Vec3> {
    corners_beyond(d, [0.0; 2])
}

/// `corners_out_of_sight` with `room` logical pixels at the top and at the bottom of the view counted as out of sight.
fn corners_beyond(d: &mut Driver, room: [f32; 2]) -> Vec<Vec3> {
    let outline = d.state().outline.clone();
    assert!(!outline.is_empty(), "the machine's corners");
    let [left, top, right, bottom] = d.state().view_rect;
    let aspect = (right - left) / (bottom - top);
    let [above, below] = room.map(|room| 1.0 - 2.0 * room / (bottom - top));
    let camera = camera(d);
    let tan = (std::f32::consts::FRAC_PI_4 / 2.0).tan();
    outline
        .into_iter()
        .filter(|corner| {
            let p = camera.rotation.inverse() * (*corner - camera.translation);
            let depth = -p.z;
            let (x, y) = (p.x / depth / tan, p.y / depth / tan);
            !(depth > 0.0 && x.abs() <= aspect + 2e-4 && y <= above + 2e-4 && -y <= below + 2e-4)
        })
        .collect()
}

#[test]
fn a_drag_in_the_view_turns_the_camera_about_its_target() {
    let mut d = Driver::new();
    let (yaw, pitch, distance, target) = {
        let o = &d.state().orbit;
        (o.yaw, o.pitch, o.distance, o.target)
    };
    // 0.005 rad per pixel: 200 pixels left is 1 rad of yaw, 60 pixels down 0.3 rad of pitch. The input is taken in the
    // frame it is sent in, so the drag has turned the camera when it returns.
    let from = d.in_view();
    d.drag(MouseButton::Left, from, Vec2::new(-200.0, 60.0), 10);
    let o = &d.state().orbit;
    assert!((o.yaw - (yaw + 1.0)).abs() < 1e-4, "yaw {} from {yaw}", o.yaw);
    assert!((o.pitch - (pitch + 0.3)).abs() < 1e-4, "pitch {} from {pitch}", o.pitch);
    assert_eq!((o.distance, o.target), (distance, target));
    // The camera stands `distance` from the target, looking at it.
    let (yaw, pitch) = (o.yaw, o.pitch);
    // It glides there.
    d.camera_still();
    let camera = camera(&mut d);
    assert!((camera.translation.distance(target) - distance).abs() < 1e-4);
    assert!(camera.forward().dot((target - camera.translation).normalize()) > 0.9999);
    let expected = Quat::from_euler(EulerRot::YXZ, yaw, -pitch, 0.0);
    // By its axes: the angle between two nearly equal turns is worked out no finer than some 5e-4 in single precision.
    for axis in [Vec3::X, Vec3::Y] {
        assert!((camera.rotation * axis).abs_diff_eq(expected * axis, 1e-4), "{:?}", camera.rotation);
    }
    // The pitch stops short of straight up or down.
    d.drag(MouseButton::Left, from, Vec2::new(0.0, 500.0), 10);
    assert!((d.state().orbit.pitch - 1.55).abs() < 1e-6, "{}", d.state().orbit.pitch);
}

/// Where egui saw the pointer last, and whether a button was down: the sign that a move or a release was taken.
fn pointer(d: &mut Driver) -> (Option<egui::Pos2>, bool) {
    let mut contexts = d.app.world_mut().query::<&mut EguiContext>();
    let ctx = contexts.iter_mut(d.app.world_mut()).next().unwrap().get_mut().clone();
    ctx.input(|i| (i.pointer.latest_pos(), i.pointer.any_down()))
}

#[test]
fn a_drag_that_starts_on_a_panel_does_not_turn_the_camera() {
    let mut d = Driver::new();
    let (yaw, pitch) = (d.state().orbit.yaw, d.state().orbit.pitch);
    // From the empty lower part of the setup panel into the view, and from the top bar's empty right end. Each drag is
    // taken when the pointer stands where it ended, released: only then does "the camera did not turn" mean anything.
    let [left, top, _, bottom] = d.state().view_rect;
    for (from, by) in [
        (Vec2::new(left - 120.0, bottom - 40.0), Vec2::new(400.0, -100.0)),
        (Vec2::new(1590.0, top - 5.0), Vec2::new(-600.0, 200.0)),
    ] {
        d.drag(MouseButton::Left, from, by, 10);
        let end = from + by;
        d.wait("the drag taken", |d| d.app.world().resource::<ButtonInput<MouseButton>>().get_pressed().len() == 0);
        assert_eq!(pointer(&mut d), (Some(egui::pos2(end.x, end.y)), false));
        assert_eq!((d.state().orbit.yaw, d.state().orbit.pitch), (yaw, pitch));
    }
    // Nor does one on the view's own controls (the deflections' slider sits there): the slider moves instead, the
    // sign that the drag was taken.
    // Found by its label: the timeline's slider lies over the view too.
    d.state_mut().overlays.controls = true;
    d.settle();
    let view = d.regions()[4];
    let label = d.tr("ui-view-exaggeration");
    let slider = d.find_where("the deflections' slider over the view", |w| {
        w.role == Role::Slider && w.label == label && view.contains_rect(w.rect)
    });
    let exaggerate = slider.rect.center();
    d.drag(MouseButton::Left, Vec2::new(exaggerate.x, exaggerate.y), Vec2::new(300.0, 100.0), 10);
    d.wait("the slider moved", |d| d.state().model.exaggeration > 1.0);
    d.settle();
    let model = &d.state().model;
    let label =
        model.tr.tr_arg("ui-view-real-scale", &sim_app::numbers::shown(&model.exaggeration.to_string())).to_string();
    d.click(Role::Button, &label);
    d.wait("true scale", |d| d.state().model.exaggeration == 1.0);
    assert_eq!((d.state().orbit.yaw, d.state().orbit.pitch), (yaw, pitch));
}

#[test]
fn the_wheel_zooms_within_its_limits_and_only_over_the_view() {
    let mut d = Driver::new();
    let at = d.in_view();
    d.move_to(at);
    let distance = d.state().orbit.distance;
    // A notch is a tenth nearer; one back out again is a ninth further. The wheel is taken in the frame it is sent in.
    d.wheel(1.0, MouseScrollUnit::Line);
    assert!((d.state().orbit.distance - distance * 0.9).abs() < 1e-5);
    d.wheel(-1.0, MouseScrollUnit::Line);
    assert!((d.state().orbit.distance - distance).abs() < 1e-5);
    // A touchpad's pixels: 50 of them as a notch, not a jump to the nearest.
    d.wheel(50.0, MouseScrollUnit::Pixel);
    assert!((d.state().orbit.distance - distance * 0.9).abs() < 1e-4, "{}", d.state().orbit.distance);
    for _ in 0..40 {
        d.wheel(3.0, MouseScrollUnit::Line);
    }
    assert_eq!(d.state().orbit.distance, 0.2);
    for _ in 0..60 {
        d.wheel(-3.0, MouseScrollUnit::Line);
    }
    assert_eq!(d.state().orbit.distance, 20.0);
    // Over a panel the wheel scrolls the panel: the pointer is seen there first, then the wheel leaves the camera.
    let [left, _, _, bottom] = d.state().view_rect;
    let panel = Vec2::new(left - 100.0, bottom - 100.0);
    d.move_to(panel);
    assert_eq!(pointer(&mut d).0, Some(egui::pos2(panel.x, panel.y)));
    d.wheel(5.0, MouseScrollUnit::Line);
    assert_eq!(d.state().orbit.distance, 20.0);
    // The same wheel back over the view zooms: the wheel was not lost.
    d.move_to(at);
    d.wheel(5.0, MouseScrollUnit::Line);
    assert!(d.state().orbit.distance < 20.0);
}

#[test]
fn a_drag_with_the_right_or_middle_button_pans_the_target() {
    let mut d = Driver::new();
    let (target, distance, yaw) = (d.state().orbit.target, d.state().orbit.distance, d.state().orbit.yaw);
    let [_, top, _, bottom] = d.state().view_rect;
    // The point under the pointer stays under it: a pixel is 2 d tan(22.5 deg) / (view height) at the target.
    let per_pixel = 2.0 * distance * (std::f32::consts::FRAC_PI_8).tan() / (bottom - top);
    let from = d.in_view();
    d.drag(MouseButton::Right, from, Vec2::new(100.0, 0.0), 5);
    let right = camera(&mut d).right();
    let moved = d.state().orbit.target - target;
    assert!((moved - -right * 100.0 * per_pixel).length() < 1e-4, "{moved} against {}", -right * 100.0 * per_pixel);
    let target = d.state().orbit.target;
    d.drag(MouseButton::Middle, from, Vec2::new(0.0, 50.0), 5);
    let up = camera(&mut d).up();
    let moved = d.state().orbit.target - target;
    assert!((moved - up * 50.0 * per_pixel).length() < 1e-4, "{moved}");
    // Panning neither turns nor zooms, and a right click is no pick.
    assert_eq!((d.state().orbit.yaw, d.state().orbit.distance), (yaw, distance));
    assert_eq!(d.state().panels.part, None);
}

#[test]
fn the_view_presets_put_the_camera_where_they_say_with_the_machine_in_view() {
    let mut d = Driver::new();
    // (button, where the camera looks from, seen from the target)
    for (key, from, yaw, pitch) in [
        ("ui-view-front", Vec3::Z, 0f32, 0f32),
        ("ui-view-side", Vec3::X, 90.0, 0.0),
        ("ui-view-top", Vec3::Y, 0.0, 89.0),
        ("ui-view-iso", Vec3::new(30f32.to_radians().sin(), 0.0, 30f32.to_radians().cos()), 30.0, 20.0),
    ] {
        // Turned away first, so that each preset has to move the camera.
        let at = d.in_view();
        d.drag(MouseButton::Left, at, Vec2::new(77.0, -40.0), 4);
        d.button_of(key);
        let expected = match key {
            "ui-view-top" => Vec3::new(0.0, 89f32.to_radians().sin(), 89f32.to_radians().cos()),
            "ui-view-iso" => {
                let pitch = 20f32.to_radians();
                Vec3::new(from.x * pitch.cos(), pitch.sin(), from.z * pitch.cos())
            }
            _ => from,
        };
        // Until the preset is taken and the camera stands still, framed.
        let angles = (yaw.to_radians(), pitch.to_radians());
        d.wait(&format!("{key} taken"), |d| (d.state().orbit.yaw, d.state().orbit.pitch) == angles);
        d.camera_still();
        let camera = camera(&mut d);
        let seen_from = (camera.translation - d.state().orbit.target).normalize();
        assert!(seen_from.distance(expected) < 1e-4, "{key}: from {seen_from}, expected {expected}");
        // Clear of the folded controls on top and the timeline below (`OVERLAY_ROOM`).
        assert_eq!(corners_beyond(&mut d, OVERLAY_ROOM), Vec::<Vec3>::new(), "{key}");
        // Framed: zoomed in a little, a corner goes under them.
        d.state_mut().orbit.distance *= 0.8;
        d.camera_still();
        assert!(!corners_beyond(&mut d, OVERLAY_ROOM).is_empty(), "{key}: not framed but far off");
    }
}

#[test]
fn a_window_resize_keeps_the_machine_in_view() {
    let mut d = Driver::new();
    assert!(corners_out_of_sight(&mut d).is_empty());
    for (width, height) in [(1280.0, 720.0), (1000.0, 800.0), (1920.0, 1080.0), (1280.0, 720.0)] {
        d.resize(width, height);
        // The panels keep their widths and the scopes their height: the view takes what the window gained or lost.
        let size = |d: &Driver| {
            let [left, top, right, bottom] = d.state().view_rect;
            (right - left, bottom - top)
        };
        d.wait(&format!("the view at {width} x {height}"), |d| size(d) == (width - 700.0, height - 302.0));
        d.camera_still();
        assert_eq!(corners_out_of_sight(&mut d), Vec::<Vec3>::new(), "{width} x {height}");
    }
}

/// A camera the user has moved stays where it is when the window changes; the view presets, a double click on the empty
/// floor or another machine frame the machine again.
#[test]
fn a_camera_the_user_moved_stays_through_a_resize() {
    let mut d = Driver::new();
    d.resize(1280.0, 720.0);
    d.camera_still();
    let at = d.in_view();
    d.drag(MouseButton::Left, at, Vec2::new(60.0, 10.0), 4);
    d.camera_still();
    let before = camera(&mut d);
    d.resize(1920.0, 1080.0);
    d.wait("the wider view", |d| d.state().view_rect[2] - d.state().view_rect[0] > 1000.0);
    d.camera_still();
    let after = camera(&mut d);
    assert!(before.translation.distance(after.translation) < 1e-3, "{before:?} then {after:?}");
    d.button_of("ui-view-iso");
    d.wait("framed again", |d| !d.state().moved && !d.state().fit);
    d.camera_still();
    assert!(corners_out_of_sight(&mut d).is_empty());
    assert!(camera(&mut d).translation.distance(before.translation) > 0.1);
}

#[test]
fn pause_speed_units_and_theme_from_the_top_bar() {
    let mut d = Driver::new();
    d.button_of("ui-pause");
    d.wait("paused", |d| d.state().model.paused);
    d.button_of("ui-resume");
    d.wait("running", |d| !d.state().model.paused);
    // The speed slider is logarithmic from 0.01 to 10 and shows two decimals. A click at a fifth of the widget gave 0.03
    // (measured; 0.01 * 1000^0.2 = 0.040 for a fifth of the range, less where egui keeps the handle clear of the ends):
    // low in the range, above its start.
    let slider = d.first_in(TOP, Role::Slider).rect;
    d.click_at(Vec2::new(slider.left() + slider.width() * 0.2, slider.center().y));
    d.wait("the speed set", |d| d.state().model.speed != 1.0);
    let speed = d.state().model.speed;
    assert!((0.015..=0.045).contains(&speed), "{speed}");
    // The range reaches to 10 (it ended at 2): a click near the right end is above 2 (8 measured).
    d.click_at(Vec2::new(slider.right() - slider.height() / 2.5, slider.center().y));
    d.wait("the speed at the end", |d| d.state().model.speed != speed);
    assert!(d.state().model.speed > 2.0, "{}", d.state().model.speed);
    for key in ["ui-units-rpm", "ui-units-mm", "ui-theme-light"] {
        let label = d.tr(key);
        d.click(Role::CheckBox, &label);
        d.find_where(key, |w| w.role == Role::CheckBox && w.label == label && w.toggled == Some(true));
    }
    let (units, panels) = (d.state().model.units, d.state().panels);
    assert!(units.rpm && units.mm && panels.light);
}

#[test]
fn the_motion_tab_drives_the_machine() {
    let mut d = Driver::new();
    // Drawn from the machine's first frame, which may come a poll after the window opens.
    let tool = |d: &Driver| d.state().model.scene.tool;
    let still = d.eventually("the tool drawn", |d| tool(d).ok_or_else(|| "no tool yet".to_string()));
    d.button_of("ui-start-cycle");
    d.wait("the cycle moves the tool", |d| {
        tool(d).is_some_and(|now| (0..3).map(|i| (now[i] - still[i]).abs()).sum::<f64>() > 1e-3)
    });
    d.button_of("ui-stop");
    d.button_of("ui-disable");
    d.button_of("ui-enable");
    // The first axis's target typed into its field: a click opens it for typing, Enter takes it.
    let field = d.first_in(SETUP, Role::SpinButton).rect;
    d.type_into(field, "0.05");
    d.enter();
    d.wait("the target taken", |d| d.state().model.target[0] == 0.05);
    d.button_of("ui-move");
    let before = d.state().model.scene.clone();
    d.wait("the move moves the parts", |d| d.state().model.scene.parts != before.parts);
}

/// A number of the config's parameter panel, and its path.
fn some_parameter(d: &Driver) -> (String, f64) {
    let groups = d.state().model.param_groups();
    groups
        .iter()
        .flat_map(|g| &g.params)
        .find_map(|(path, _, value)| value.as_float().filter(|v| *v > 0.0).map(|v| (path.clone(), v)))
        .expect("a number in the config")
}

#[test]
fn a_value_typed_in_the_parameter_panel_reaches_the_simulation_and_a_bad_one_is_refused() {
    let mut d = Driver::new();
    d.tab("ui-parameters");
    let (path, old) = some_parameter(&d);
    // Found again before each value: the messages strip on top of the panel moves it down with the first message.
    let field = |d: &mut Driver| d.first_in(SETUP, Role::TextInput).rect;
    let new = old * 1.1;
    let at = field(&mut d);
    d.type_into(at, &format!("{path} = {new}"));
    d.enter();
    d.wait("the value set", |d| d.state().model.config.f64(&path).ok() == Some(new));
    // A word for a number, by the button: refused with its message, shown under the field, and the value kept.
    let at = field(&mut d);
    d.type_into(at, &format!("{path} = \"fast\""));
    d.button_of("ui-set-value-apply");
    d.wait("the word refused", |d| d.messages().len() == 1);
    assert_eq!(d.state().model.config.f64(&path).unwrap(), new);
    let (key, detail) = d.state().model.messages.last().cloned().expect("a message");
    let shown = d.state().model.tr.tr_arg(key, &detail);
    d.find_where(&format!("{shown} shown"), |w| w.role == Role::Label && w.value == shown);
    // A key the config does not have.
    let at = field(&mut d);
    d.type_into(at, "no.such.key = 1");
    d.enter();
    d.wait("the key refused", |d| d.messages().len() == 2);
    // A value outside what the simulation takes comes back from it, refused, and the value before stays. Its answer is
    // also the sign that the simulation has answered the value before it, which it took: that one brought no message.
    let at = field(&mut d);
    d.type_into(at, &format!("{path} = -1.0"));
    d.enter();
    d.wait("the simulation's refusal", |d| d.messages().len() == 3);
    d.wait("the value before back", |d| d.state().model.config.f64(&path).ok() == Some(new));
    assert_eq!(d.messages().len(), 3, "{:?}", d.messages());
}

#[test]
fn a_drag_on_a_parameter_changes_it() {
    let mut d = Driver::new();
    d.tab("ui-parameters");
    // The first group opened (it opens with an animation: until its controls stand still), its first number dragged.
    let groups = d.state().model.param_groups();
    let group = d.tr(&groups[0].key);
    d.click(Role::Button, &group);
    let (path, old) = groups[0]
        .params
        .iter()
        .find_map(|(path, _, value)| value.as_float().map(|v| (path.clone(), v)))
        .expect("a number in the first group");
    let is_field = |w: &Widget| w.role == Role::SpinButton && w.value.parse::<f64>().ok() == Some(old);
    d.find_where("the group's first number", is_field);
    d.settle();
    let at = d.find_where("the group's first number", is_field).rect.center();
    // One percent a pixel; egui counts a drag from a few pixels on: 40 pixels make some 30 percent.
    d.drag(MouseButton::Left, Vec2::new(at.x, at.y), Vec2::new(40.0, 0.0), 10);
    d.wait("the value dragged", |d| d.state().model.config.f64(&path).ok() != Some(old));
    let now = d.state().model.config.f64(&path).unwrap();
    assert!(now / old > 1.2 && now / old < 1.45, "{path}: {old} to {now}");
}

/// A message that arrives during a drag (the strip on top of the panel appears) does not end the drag: the field keeps
/// following the pointer. Half the drag, a message, the other half: the second half changes the value as much again.
#[test]
fn a_message_during_a_drag_does_not_end_it() {
    let mut d = Driver::new();
    d.tab("ui-parameters");
    let groups = d.state().model.param_groups();
    let group = d.tr(&groups[0].key);
    d.click(Role::Button, &group);
    let (path, old) = groups[0]
        .params
        .iter()
        .find_map(|(path, _, value)| value.as_float().map(|v| (path.clone(), v)))
        .expect("a number in the first group");
    let is_field = |w: &Widget| w.role == Role::SpinButton && w.value.parse::<f64>().ok() == Some(old);
    d.find_where("the group's first number", is_field);
    d.settle();
    let at = d.find_where("the group's first number", is_field).rect.center();
    let from = Vec2::new(at.x, at.y);
    d.move_to(from);
    d.button(MouseButton::Left, ButtonState::Pressed);
    for i in 1..=10 {
        d.move_to(from + Vec2::new(4.0 * i as f32, 0.0));
    }
    d.wait("the first half taken", |d| d.state().model.config.f64(&path).ok() != Some(old));
    let half = d.state().model.config.f64(&path).unwrap();
    assert!(d.messages().is_empty(), "{:?}", d.messages());
    d.state_mut().model.messages.push(("ui-job-cancelled", String::new()));
    d.frames(2);
    for i in 11..=20 {
        d.move_to(from + Vec2::new(4.0 * i as f32, 0.0));
    }
    d.button(MouseButton::Left, ButtonState::Released);
    d.frames(2);
    let end = d.state().model.config.f64(&path).unwrap();
    // 40 more pixels at one percent of the value each: some 40 % on top of the first half's value.
    assert!(end / half > 1.25, "{path}: {old}, {half} after the first half, {end} at the end");
}

#[test]
fn an_effect_switch_reaches_the_config_and_stays() {
    let mut d = Driver::new();
    d.tab("ui-effects");
    let (path, _, on) = d.state().model.effects().remove(0);
    let switch = d.first_in(SETUP, Role::CheckBox);
    assert_eq!(switch.toggled, Some(on));
    let at = switch.rect.center();
    d.click_at(Vec2::new(at.x, at.y));
    // Until the session has taken the switch (on a busy machine 60 frames went by before it had), and the box shows it.
    d.wait("the switch in the config", |d| d.state().model.config.bool(&path).ok() == Some(!on));
    d.eventually("the switch shown", |d| {
        let shown = d.first_in(SETUP, Role::CheckBox).toggled;
        if shown == Some(!on) { Ok(()) } else { Err(format!("{shown:?}")) }
    });
    // And stays: the simulation's answer to the edit (were it a refusal, the old value would be back) is seen by
    // a later edit's answer. The refusal of a negative number is that later answer.
    let (number, value) = some_parameter(&d);
    d.state_mut().model.set_value(&format!("{number} = -1.0"));
    d.wait("the simulation's answer", |d| !d.messages().is_empty());
    assert_eq!(d.state().model.config.f64(&number).unwrap(), value);
    assert_eq!(d.state().model.config.bool(&path).unwrap(), !on, "{:?}", d.messages());
}

#[test]
fn a_config_file_that_does_not_exist_is_said_and_changes_nothing() {
    let mut d = Driver::new();
    d.tab("ui-config");
    let config = d.state().model.config.clone();
    let field = d.first_in(SETUP, Role::TextInput).rect;
    d.type_into(field, "no-such-file.toml");
    d.wait("the file typed", |d| d.state().model.inputs.config_file == "no-such-file.toml");
    d.button_of("ui-config-open");
    d.wait("the file refused", |d| !d.messages().is_empty());
    assert_eq!(d.state().model.config, config);
    assert_eq!(d.messages().len(), 1, "{:?}", d.messages());
    // Tab moves on to the next field: the part names, typed in turn.
    d.tab("ui-config");
    let fields = d.eventually("the part fields", |d| {
        let fields = d.in_region(SETUP, Role::TextInput);
        if fields.len() > 2 { Ok(fields) } else { Err(format!("{} fields", fields.len())) }
    });
    let supply = d.state().model.inputs.parts[1].clone();
    d.type_into(fields[1].rect, "M1");
    // The motor's catalogue list is next, then the supply's field.
    d.key(KeyCode::Tab, Key::Tab);
    d.key(KeyCode::Tab, Key::Tab);
    d.type_text("x");
    let expected = ("M1".to_string(), format!("{supply}x"));
    let typed = |d: &Driver| (d.state().model.inputs.parts[0].clone(), d.state().model.inputs.parts[1].clone());
    d.wait("both typed", |d| typed(d) == expected);
}

/// Picks `entry` in the list whose shown value is `shown`.
fn pick(d: &mut Driver, shown: &str, entry: &str) {
    let combo = d.find_where(&format!("the list showing {shown}"), |w| w.role == Role::ComboBox && w.value == shown);
    d.click_at(Vec2::new(combo.rect.center().x, combo.rect.center().y));
    d.click(Role::Button, entry);
}

#[test]
fn the_machine_and_the_language_are_picked_from_their_lists() {
    let mut d = Driver::new();
    let (bounds, title) = (d.state().bounds, d.app.world().get::<Window>(d.window).unwrap().title.clone());
    let (machine, other) = (d.tr(MACHINES[0].key), d.tr(MACHINES[1].key));
    pick(&mut d, &machine, &other);
    d.wait("the other machine", |d| d.state().model.entry.id == MACHINES[1].id);
    d.wait("the new machine is framed", |d| d.state().bounds != bounds && !d.state().fit);
    d.camera_still();
    assert!(corners_out_of_sight(&mut d).is_empty());
    let (english, german) = (d.tr("lang-en"), d.tr("lang-de"));
    pick(&mut d, &english, &german);
    d.wait("German", |d| d.state().model.lang == "de");
    assert_ne!(d.app.world().get::<Window>(d.window).unwrap().title, title);
}

/// The labels of every widget the window shows, with the tabs of both side panels opened in turn.
fn every_label(d: &mut Driver) -> std::collections::BTreeSet<String> {
    let mut labels = std::collections::BTreeSet::new();
    let setup = ["ui-motion", "ui-effects", "ui-parameters", "ui-config"];
    let tools = [
        "ui-analysis",
        "ui-effect-views",
        "ui-search",
        "ui-design",
        "ui-path",
        "ui-trace",
        "ui-sweep-tab",
        "ui-tuning",
        "ui-loop-tab",
    ];
    for key in setup.iter().chain(&tools) {
        d.tab(key);
        for w in d.widgets() {
            let text = if w.label.is_empty() { w.value } else { w.label };
            if text.chars().any(char::is_alphabetic) {
                labels.insert(text);
            }
        }
    }
    labels
}

#[test]
fn every_label_changes_with_the_language() {
    let mut english = Driver::new();
    let mut german = Driver::of(MACHINES[0], "de");
    let (en, de) = (every_label(&mut english), every_label(&mut german));
    // The same in both languages: unit symbols, what the fields hold (a supply, a ranking's keyword), and the words
    // that are German too. Anything else here was left untranslated. (Numbers with a unit, as the timeline's time, are
    // the same in both; which plots have drawn yet depends on the clock.)
    let same: Vec<&str> = en
        .intersection(&de)
        .map(String::as_str)
        .filter(|l| !l.starts_with(|c: char| c == '+' || c == '-' || c.is_ascii_digit()) || *l == "400v")
        .collect();
    let alike = [
        "400v",
        "cost",
        "N m",
        "m",
        "mm",
        "mrad/s",
        "µrad/s",
        "µm",
        "µrad",
        "Position [m]",
        "Simulation",
        "Live",
        "Motor",
    ];
    let alike = [
        &alike[..],
        &[
            "Motor A",
            "Motor A [N m]",
            "Motor B",
            "Motor B [N m]",
            "Pause",
            "Plan",
            "Filter",
            "FMU…",
            "examples/line.toml",
        ],
    ]
    .concat();
    // The cycle's bars, "Segment 1" and on, and a coordinate, "x -150".
    let coordinate = |l: &str| l.split_once(' ').is_some_and(|(axis, v)| axis.len() == 1 && v.parse::<f64>().is_ok());
    let numbered = |l: &str| l.starts_with("Segment ") || coordinate(l);
    let untranslated: Vec<_> = same.iter().filter(|l| !alike.contains(l) && !numbered(l)).collect();
    assert!(untranslated.is_empty(), "{untranslated:?}");
    assert!(same.len() > 10 && de.len() > 50, "{} labels in German", de.len());
}

/// Widgets of the window that overlap each other, or that stick out sideways from the panel they are in. Which panel
/// (or area over the view) a widget is in is told by the accessibility tree: the one of the panel's anchor (its first
/// tab, the machine's list, the view's first preset, ...) with which it shares the most enclosing nodes. A widget
/// above or below its panel's edge is scrolled out of sight and not looked at.
fn layout_problems(d: &mut Driver) -> Vec<String> {
    let regions = d.regions();
    let anchors: Vec<String> =
        ["ui-motion", "ui-analysis", "ui-scopes-live", "ui-view-front", "ui-timeline-live"].map(|k| d.tr(k)).into();
    let machine = d.tr(d.state().model.entry.key);
    let widgets: Vec<Widget> = d
        .widgets()
        .into_iter()
        // Scroll bars float over a panel's edge by design.
        .filter(|w| {
            w.rect.is_positive()
                && !matches!(w.role, Role::TextRun | Role::GenericContainer | Role::Unknown | Role::ScrollBar)
        })
        .collect();
    let anchors: Vec<(&Widget, usize)> = widgets
        .iter()
        .filter(|w| anchors.contains(&w.label) || (w.role == Role::ComboBox && w.value == machine))
        .filter_map(|w| Some((w, regions.iter().position(|r| r.contains_rect(w.rect))?)))
        .collect();
    let shared = |a: &Widget, b: &Widget| a.within.iter().zip(&b.within).take_while(|(x, y)| x == y).count();
    let mut problems = Vec::new();
    let mut shown = Vec::new();
    for w in &widgets {
        let Some(&(_, region)) = anchors.iter().max_by_key(|(anchor, _)| shared(anchor, w)) else { continue };
        let area = regions[region];
        if w.rect.top() < area.top() - 0.5 || w.rect.bottom() > area.bottom() + 0.5 {
            continue;
        }
        if w.rect.left() < area.left() - 0.5 || w.rect.right() > area.right() + 0.5 {
            problems.push(format!("cut off: {:?} {:?} {:?} at {:?} in {area:?}", w.role, w.label, w.value, w.rect));
        } else {
            shown.push(w);
        }
    }
    for (i, a) in shown.iter().enumerate() {
        for b in &shown[i + 1..] {
            let overlap = a.rect.intersect(b.rect);
            // A widget's own text inside it is no overlap; nor is a label wrapped over rows, whose box spans from the
            // middle of its first row (where the widgets before it stand) to the left of its last.
            let wrapped = |w: &Widget| w.role == Role::Label && w.rect.height() > 30.0;
            if overlap.width() > 1.0
                && overlap.height() > 1.0
                && !a.rect.contains_rect(b.rect)
                && !b.rect.contains_rect(a.rect)
                && !wrapped(a)
                && !wrapped(b)
            {
                problems.push(format!(
                    "overlap: {:?} {:?}{:?} {:?} and {:?} {:?}{:?} {:?}",
                    a.role, a.label, a.value, a.rect, b.role, b.label, b.value, b.rect
                ));
            }
        }
    }
    problems
}
#[test]
fn nothing_is_cut_off_or_overlaps_in_either_language() {
    for (lang, size) in
        [("en", (1600.0, 900.0)), ("de", (1600.0, 900.0)), ("en", (1280.0, 720.0)), ("de", (1280.0, 720.0))]
    {
        let mut d = Driver::of(MACHINES[0], lang);
        d.resize(size.0, size.1);
        let lang = format!("{lang} {size:?}");
        let mut problems = Vec::new();
        let setup = ["ui-motion", "ui-effects", "ui-parameters", "ui-config"];
        let tools = [
            "ui-analysis",
            "ui-effect-views",
            "ui-search",
            "ui-design",
            "ui-path",
            "ui-trace",
            "ui-sweep-tab",
            "ui-tuning",
            "ui-loop-tab",
        ];
        for (s, t) in setup.iter().cycle().zip(&tools) {
            d.tab(s);
            d.tab(t);
            // A problem must still be there some frames later: on Windows CI (28 November 2026) one frame had the
            // scopes 621 px tall and the timeline over the view's presets, which no run here and no other CI run showed.
            let mut found = layout_problems(&mut d);
            if !found.is_empty() {
                d.frames(10);
                found = layout_problems(&mut d);
            }
            problems.extend(found.into_iter().map(|p| format!("{lang} {s} {t}: {p}")));
        }
        problems.dedup();
        assert!(problems.is_empty(), "{}", problems.join("\n"));
        // At the default size the timeline is one row: its first button and its last on the same line.
        if size.0 == 1600.0 {
            let view = d.regions()[4];
            let row: Vec<f32> = d
                .widgets()
                .into_iter()
                .filter(|w| view.contains_rect(w.rect) && (w.label == d.tr("ui-timeline-live") || w.label == "1×"))
                .map(|w| w.rect.center().y)
                .collect();
            assert!(row.len() == 2 && (row[0] - row[1]).abs() < 1.0, "{lang}: the timeline's rows at {row:?}");
        }
    }
}

#[test]
fn space_replays_the_past_and_the_arrows_over_the_view_step_but_not_while_typing() {
    let mut d = Driver::new();
    d.button_of("ui-start-cycle");
    d.wait("scenes recorded", |d| d.state().recorded.len() > 20);
    let view = d.in_view();
    d.move_to(view);
    // Keys are taken in the frame they are sent in. Back from now, where Space only pauses, it replays;
    // far enough back that the replay does not end in its first frame.
    for _ in 0..15 {
        d.key(KeyCode::ArrowLeft, Key::ArrowLeft);
    }
    d.key(KeyCode::Space, Key::Space);
    assert!(d.state().timeline.playing && d.state().timeline.time.is_some(), "{:?}", d.state().timeline);
    d.key(KeyCode::Space, Key::Space);
    assert!(!d.state().timeline.playing);
    let at = d.state().timeline.time.unwrap();
    d.key(KeyCode::ArrowLeft, Key::ArrowLeft);
    let back = d.state().timeline.time.unwrap();
    assert!(back < at, "{back} after {at}");
    // On to the scene recorded next after it.
    let next = d.state().recorded.iter().map(|(t, _)| *t).find(|t| *t > back).unwrap();
    assert!(next >= at);
    d.key(KeyCode::ArrowRight, Key::ArrowRight);
    assert_eq!(d.state().timeline.time.unwrap(), next);
    // Typing into a field: a space is a space there, and the timeline stays, even with the pointer over the view. The
    // text arriving in the field is the sign that the keys were taken.
    d.tab("ui-parameters");
    let field = d.first_in(SETUP, Role::TextInput).rect;
    d.type_into(field, "a");
    d.move_to(view);
    let timeline = d.state().timeline;
    d.type_text(" b");
    d.key(KeyCode::ArrowLeft, Key::ArrowLeft);
    d.wait("the text typed", |d| d.state().model.inputs.assignment == "a b");
    assert_eq!(d.state().timeline, timeline);
    // Away from the view the arrows do nothing either; Space replays from everywhere, the sign that keys are taken.
    d.key(KeyCode::Escape, Key::Escape);
    d.move_to(Vec2::new(5.0, 400.0));
    d.key(KeyCode::ArrowLeft, Key::ArrowLeft);
    assert_eq!(d.state().timeline, timeline);
    d.key(KeyCode::Space, Key::Space);
    d.wait("the replay", |d| d.state().timeline.playing);
}

/// Slowed to a fiftieth, live and replayed: every picture of the 3D view shows a moment later than the one before, though
/// the scenes come and are recorded further apart than that, and the drawn parts are where the machine was then. The
/// compared run is drawn at the same moment.
#[test]
fn slow_motion_moves_in_every_picture() {
    let mut d = Driver::new();
    d.button_of("ui-start-cycle");
    d.wait("the tool on its way", |d| d.state().model.scene.time > 0.5);
    let pictures = |d: &mut Driver| -> Vec<(f64, [f64; 3])> {
        (0..80)
            .map(|_| {
                // As a screen shows them.
                std::thread::sleep(std::time::Duration::from_millis(4));
                d.frames(1);
                (d.state().drawn.time, d.state().drawn.tool.unwrap())
            })
            .collect()
    };
    // On a busy computer the simulation's own thread may wait for a moment, and nothing newer is there to be shown: one
    // smooth stretch of five shows what the view does.
    let steady = |d: &mut Driver, what: &str| {
        let mut still = Vec::new();
        for _ in 0..5 {
            let shown = pictures(d);
            still.push(shown.windows(2).filter(|w| w[1].0 <= w[0].0).count());
            if still[still.len() - 1] <= shown.len() / 20 {
                return shown;
            }
        }
        panic!("{what}: of 80 pictures {still:?} stand still");
    };
    d.app.world_mut().resource_mut::<State>().model.set_speed(0.02);
    d.wait("slowed down", |d| {
        d.state().live.iter().rev().take(9).map(|s| s.0).fold(f64::MAX, f64::min) + 2e-3 > d.state().model.scene.time
    });
    steady(&mut d, "live");
    let first = d.state().recorded.iter().find(|s| s.0 > 0.3).unwrap().0;
    let slow = ui::Timeline { time: Some(first), playing: true, speed: 0.02 };
    set_timeline(&mut d.app.world_mut().resource_mut::<State>(), slow);
    d.frames(1);
    let replay = steady(&mut d, "replayed");
    let state = d.state();
    let (time, tool) = replay[60];
    let after = state.recorded.partition_point(|s| s.0 <= time);
    let ends = [&state.recorded[after - 1], &state.recorded[after]].map(|s| s.1.tool.unwrap());
    assert!((0..3).all(|i| (tool[i] - ends[0][i]) * (tool[i] - ends[1][i]) <= 1e-12), "{tool:?} between {ends:?}");
}

#[test]
fn every_tool_tab_starts_its_computation() {
    let mut d = Driver::new();
    // Analysis: the cycle, the sensitivity, the optimiser. The error bands are switched on and off again: with them the
    // cycle took 58 minutes on a runner beside the five other computations (27 December 2026), and
    // `the_checks_get_error_bands_in_the_app` has them on every machine.
    let bands = d.tr("ui-analysis-bands");
    d.click(Role::CheckBox, &bands);
    d.wait("bands on", |d| d.state().model.inputs.bands);
    d.click(Role::CheckBox, &bands);
    d.wait("bands off", |d| !d.state().model.inputs.bands);
    for (key, kind) in [
        ("ui-analysis-run-cycle", Analysis::Cycle),
        ("ui-analysis-run-sensitivity", Analysis::Sensitivity),
        ("ui-analysis-run-optimise", Analysis::Optimise),
    ] {
        // The job just started replaced its button with a wider progress bar and Cancel, which moves the buttons after it
        // (a wrapped row): laid out again before the next is looked for, or the click lands where it was.
        // On Windows CI (25 November 2026) one such click still started nothing: clicked again while the button is
        // there. A job started replaces its button, so a second click cannot start a second job.
        d.frames(2);
        let label = d.tr(key);
        let tools = d.regions()[TOOLS];
        d.eventually(key, |d| {
            if d.state().model.running(kind) || d.state().model.has_result(kind) {
                return Ok(());
            }
            let button = d
                .widgets()
                .into_iter()
                .find(|w| w.role == Role::Button && w.label == label && tools.contains_rect(w.rect));
            if let Some(button) = button {
                d.click_at(Vec2::new(button.rect.center().x, button.rect.center().y));
            }
            Err(format!("messages: {:?}", d.messages()))
        });
    }
    // The frequency response and the tuning measure; the motor search searches.
    d.tab("ui-sweep-tab");
    d.button_of("ui-sweep-run");
    d.wait("the sweep", |d| d.state().model.running(Analysis::Sweep));
    d.tab("ui-tuning");
    d.button_of("ui-tuning-run");
    d.wait("the tuning", |d| d.state().model.tuning_running());
    d.tab("ui-search");
    d.button_of("ui-search-run");
    d.wait("the search", |d| d.state().model.running(Analysis::Search) || d.state().model.has_result(Analysis::Search));
    // A trace from a file that does not exist: said, nothing replayed.
    d.tab("ui-trace");
    let field = d.first_in(TOOLS, Role::TextInput).rect;
    d.type_into(field, "no-such-trace.csv");
    d.wait("the file typed", |d| d.state().model.inputs.trace_file == "no-such-trace.csv");
    d.button_of("ui-trace-run");
    d.wait("the trace's answer", |d| d.messages().contains(&"ui-file-unreadable"));
    assert!(!d.state().model.running(Analysis::Trace));
    // The cycle's result arrives in its tab, though it shares the processors with the five computations after it.
    d.tab("ui-analysis");
    let running = |d: &Driver| format!("analyses running: {}", d.state().model.analysis_running());
    d.eventually_within(std::time::Duration::from_secs(600), "the cycle's result", |d| {
        if d.state().model.cycle_report.is_some() { Ok(()) } else { Err(running(d)) }
    });
}

/// The design tab's error budget and learning: both run in the background and are shown with their figures; a gain the
/// loop does not allow is refused with a message.
#[test]
fn the_error_is_taken_apart_and_learnt_away() {
    let mut d = Driver::of(MACHINES[1], "en");
    d.tab("ui-design");
    {
        let mut state = d.state_mut();
        let model = &mut state.model;
        for kind in [ViewJob::ErrorBudget, ViewJob::Learn] {
            model.views.start(kind, model.entry, &model.config, &model.inputs);
        }
    }
    d.wait_result("both", |d| d.state().model.views.error_budget.is_some() && d.state().model.views.learned.is_some());
    d.settle();
    {
        let state = d.state();
        let (_, learned, verdicts) = state.model.views.learned.as_ref().unwrap();
        assert!(learned.best > 0 && !verdicts.is_empty());
        assert_eq!(state.model.views.error_budget.as_ref().unwrap().1.moments.len(), 2);
    }
    {
        let mut state = d.state_mut();
        let model = &mut state.model;
        model.inputs.learn.gain = 2.5;
        model.views.start(ViewJob::Learn, model.entry, &model.config, &model.inputs);
    }
    d.wait_result("the refusal", |d| !d.state().model.views.any_running());
    assert!(d.messages().contains(&"error-learn-unstable"), "{:?}", d.messages());
}

/// A check picked in the top bar says how its value and limit are worked out, with the numbers of the cycle analysed.
#[test]
fn a_picked_check_unfolds_its_formula() {
    let mut d = Driver::new();
    d.tab("ui-analysis");
    let label = d.tr("ui-analysis-run-cycle");
    let tools = d.regions()[TOOLS];
    let run =
        d.find_where("run the cycle", |w| w.role == Role::Button && w.label == label && tools.contains_rect(w.rect));
    d.click_at(Vec2::new(run.rect.center().x, run.rect.center().y));
    d.wait_result("the cycle's result", |d| d.state().model.cycle_report.is_some());
    d.state_mut().panels.check = Some("motor-s1");
    d.settle();
    d.button_of("ui-verdict-formula");
    d.settle();
    let marks = d.state().model.cycle_marks.as_ref().unwrap();
    let texts = marks.explained.iter().flatten().filter_map(|(e, _)| e.value.as_ref()).map(|f| f.text);
    assert!(texts.into_iter().any(|t| t == "sqrt(A / T)"));
}

#[test]
fn a_path_from_a_file_is_planned_run_and_drawn_as_two_lines() {
    let mut d = Driver::new();
    d.tab("ui-path");
    let field = d.first_in(TOOLS, Role::TextInput).rect;
    let file = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/corner.path");
    d.type_into(field, file);
    d.wait("the file typed", |d| d.state().model.inputs.path_file == file);
    d.button_of("ui-path-run");
    d.wait_result("the path's analysis", |d| d.state().model.path_run.is_some());
    // The planned line, and the travelled one as the machine runs it.
    assert!(d.state().model.path_run.as_ref().unwrap().scene_line.len() > 10);
    d.wait("the travelled path", |d| d.state().model.trail.as_ref().is_some_and(|t| t.len() > 10));
    // The plan is drawn wider and a little behind, so that the travelled line over it shows: drawn alike, at the same
    // depth, the second line lost the depth test to the first and only the plan was seen.
    // (Checked by eye in the pictures; here that the plan's line is configured so.)
    let store = d.app.world().resource::<GizmoConfigStore>();
    let (planned, travelled) =
        (store.config::<PlanLine>().0, store.config::<bevy::gizmos::config::DefaultGizmoConfigGroup>().0);
    let edge = store.config::<TrailEdge>().0;
    assert!(planned.depth_bias > edge.depth_bias && edge.depth_bias > travelled.depth_bias);
    assert!(planned.line.width > edge.line.width && edge.line.width > travelled.line.width);
    // The other palette is of the lines already drawn too, with the machine at a stand.
    d.state_mut().model.set_paused(true);
    d.state_mut().overlays.trail = ui::TrailColor::Plain;
    for distinct in [false, true] {
        d.state_mut().panels.distinct = distinct;
        d.state_mut().themed = false;
        d.frames(100);
        let color = |of: &trail::LineOf| match of {
            trail::LineOf::Travelled => palette(ui::measured()),
            trail::LineOf::Edge => TRAIL_EDGE,
            _ => palette(ui::planned()),
        };
        let world = d.app.world_mut();
        let mut lines = world.query::<(&Gizmo, &trail::LineOf)>();
        let assets = world.resource::<Assets<GizmoAsset>>();
        let drawn = lines.iter(world).map(|(line, of)| (assets.get(&line.handle).unwrap(), color(of)));
        let drawn: Vec<_> = drawn.map(|(line, color)| (line.buffer().strip_colors[0].with_alpha(1.0), color)).collect();
        assert!(drawn.len() > 1);
        drawn.iter().for_each(|(own, color)| assert_eq!(*own, LinearRgba::from(*color), "{distinct}"));
    }
}

/// The workpiece's frame of the Path tab puts a drawing where it says, and what the drawing holds is said.
#[test]
fn a_drawing_is_run_where_its_frame_puts_it() {
    let mut d = Driver::new();
    d.tab("ui-path");
    let file = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/plate.dxf");
    d.state_mut().model.inputs.path_file = file.into();
    d.settle();
    for key in ["ui-path-frame", "ui-path-drawing"] {
        let label = d.tr(key);
        d.click(Role::CheckBox, &label);
        d.settle();
    }
    assert_eq!(d.state().model.inputs.path_drawing, Some([0.1, 0.0]));
    d.state_mut().model.inputs.path_frame = Some([0.4, 0.0, 0.2, 0.0, 0.0, 0.0]);
    press(&mut d, "ui-path-run");
    d.wait_result("the drawing's analysis", |d| d.state().model.path_run.is_some());
    let state = d.state();
    let run = state.model.path_run.as_ref().unwrap();
    assert!(run.notes.len() == 1 && run.notes[0].ends_with('2'), "{:?}", run.notes);
    let low = run.points.iter().map(|(_, p)| p[1]).fold(f64::INFINITY, f64::min);
    assert!((low - 0.2).abs() < 1e-6, "{low}");
    // It is cut at a feed: every simulation that runs it knows where, so that the process force acts there.
    assert!(matches!(run.command, Command::FedTrajectory(..)));
}

#[test]
fn repeated_clicks_on_an_analysis_start_it_once() {
    let mut d = Driver::new();
    let label = d.tr("ui-analysis-run-cycle");
    let tools = d.regions()[TOOLS];
    let button = d.find_where("the cycle's button", |w| {
        w.role == Role::Button && w.label == label && tools.contains_rect(w.rect)
    });
    let at = Vec2::new(button.rect.center().x, button.rect.center().y);
    // Five clicks, each taken (egui saw it pressed and let go there) before the next.
    for _ in 0..5 {
        d.move_to(at);
        d.button(MouseButton::Left, ButtonState::Pressed);
        assert_eq!(pointer(&mut d), (Some(egui::pos2(at.x, at.y)), true));
        d.button(MouseButton::Left, ButtonState::Released);
        assert_eq!(pointer(&mut d), (Some(egui::pos2(at.x, at.y)), false));
    }
    d.wait("the analysis", |d| d.state().model.running(Analysis::Cycle));
    // From the first click on, a spinner stands where the button was, and in the top bar none: the later clicks
    // found no button to start another.
    assert!(!d.has(Role::Button, &label));
}

/// While an analysis runs the tools panel has a Cancel button where the spinner is (and a bar of its runs once it has
/// counted some); a click on it ends the job with the message that it was cancelled, and the button to start is back.
#[test]
fn a_running_analysis_has_a_cancel_button_that_cancels_it() {
    let mut d = Driver::new();
    // A thousand sampled bands: far longer than the clicks take.
    (d.state_mut().model.inputs.bands, d.state_mut().model.inputs.samples) = (true, 1000);
    let (run, cancel) = (d.tr("ui-analysis-run-cycle"), d.tr("ui-job-cancel"));
    d.click(Role::Button, &run);
    d.wait("the analysis", |d| d.state().model.running(Analysis::Cycle));
    let tools = d.regions()[TOOLS];
    let button = d.find_where("the cancel button", |w| {
        w.role == Role::Button && w.label == cancel && tools.contains_rect(w.rect)
    });
    d.click_at(Vec2::new(button.rect.center().x, button.rect.center().y));
    d.wait("the analysis ended", |d| !d.state().model.running(Analysis::Cycle));
    assert!(d.messages().contains(&"ui-job-cancelled"), "{:?}", d.messages());
    assert!(d.state().model.cycle_report.is_none());
    let tools = d.regions()[TOOLS];
    d.find_where("the cycle's button again", |w| {
        w.role == Role::Button && w.label == run && tools.contains_rect(w.rect)
    });
}

#[test]
fn switching_the_machine_during_an_analysis_leaves_no_stale_result() {
    let mut d = Driver::new();
    let label = d.tr("ui-analysis-run-cycle");
    d.click(Role::Button, &label);
    d.wait("the analysis", |d| d.state().model.running(Analysis::Cycle));
    let (machine, other) = (d.tr(MACHINES[0].key), d.tr(MACHINES[1].key));
    pick(&mut d, &machine, &other);
    d.wait("the other machine", |d| d.state().model.entry.id == MACHINES[1].id);
    assert!(!d.state().model.running(Analysis::Cycle));
    // As long as the first machine's analysis takes, and then some: nothing of it arrives.
    let mut first = Driver::new();
    let start = std::time::Instant::now();
    first.click(Role::Button, &label);
    first.wait_result("the first machine's analysis", |d| d.state().model.cycle_report.is_some());
    drop(first);
    let deadline = start.elapsed() + std::time::Duration::from_secs(2);
    let begun = std::time::Instant::now();
    while begun.elapsed() < deadline {
        d.frames(1);
        assert!(d.state().model.cycle_report.is_none());
    }
}

#[test]
fn closing_the_window_during_an_analysis_does_not_hang() {
    let mut d = Driver::new();
    d.button_of("ui-analysis-run-optimise");
    d.wait("the optimiser", |d| d.state().model.running(Analysis::Optimise));
    let window = d.window;
    d.send(bevy::window::WindowCloseRequested { window });
    let start = std::time::Instant::now();
    d.wait("the app exits", |d| d.app.should_exit().is_some());
    drop(d);
    assert!(start.elapsed().as_secs_f64() < 10.0, "{:?}", start.elapsed());
}

#[test]
fn a_value_at_rest_beside_a_part_reads_without_a_minus() {
    let d = Driver::new();
    let model = &d.state().model;
    let label =
        |value: f64, decimals: usize| sim_core::Label { pos: [0.0; 3], owner_key: "", value, unit_key: "", decimals };
    let text = |value, decimals| ui::label_text(model, &label(value, decimals)).trim().to_string();
    assert_eq!(text(-0.0, 0), "0");
    assert_eq!(text(-0.4, 0), "0");
    assert_eq!(text(-0.0004, 3), "0.000");
    assert_eq!(text(-0.6, 0), "-1");
    assert_eq!(text(1234.5678, 1), "1234.6");
}

/// The camera frames the tool's whole travel, not only the parts where the machine starts: the shipped lift starts at
/// its lowest, 0.6 m, and rises to 1.4 m, which was cut off at the top of the view.
#[test]
fn the_first_framing_holds_the_tools_whole_travel() {
    let file = concat!(env!("CARGO_MANIFEST_DIR"), "/../../machines/scissor-lift.toml");
    let mut d = Driver::of(sim_machines::load_file(std::path::Path::new(file)).unwrap(), "en");
    let (low, high) = d.state().bounds.unwrap();
    let travel = &d.state().model.session.travel;
    let points: Vec<Vec3> = travel.iter().flat_map(|(_, line)| line.iter().map(|p| to_bevy(*p))).collect();
    assert!(points.iter().any(|p| p.y > 1.39), "the travel reaches 1.4 m: {points:?}");
    let outside: Vec<_> = points.iter().filter(|p| p.cmplt(low - 1e-4).any() || p.cmpgt(high + 1e-4).any()).collect();
    assert!(outside.is_empty(), "beyond the framed box {low} to {high}: {outside:?}");
    assert_eq!(corners_out_of_sight(&mut d), Vec::<Vec3>::new());
}

#[test]
fn the_bottom_panel_keeps_its_height_with_the_kept_runs() {
    let mut d = Driver::new();
    // 250 pixels high by default, and so it stays.
    let bottom = d.state().view_rect[3];
    assert_eq!(bottom, 900.0 - 250.0);
    // It grew by a gap a frame when it was made to keep its height wrongly: a count of frames tells, whatever the load.
    d.frames(30);
    assert_eq!(d.state().view_rect[3], bottom, "live");
    let runs = d.tr("ui-scopes-runs");
    let scopes = d.regions()[3];
    let toggle =
        d.find_where("the runs toggle", |w| w.role == Role::Button && w.label == runs && scopes.contains_rect(w.rect));
    d.click_at(Vec2::new(toggle.rect.center().x, toggle.rect.center().y));
    d.wait("the runs view", |d| d.state().panels.runs_view);
    d.settle();
    assert_eq!(d.state().view_rect[3], bottom, "with no run kept");
    d.tab("ui-runs");
    d.button_of("ui-runs-keep-live");
    d.wait("a run kept", |d| d.state().model.runs.iter().count() == 1);
    // Until its plots are drawn (the panel's controls standing still), then the panel is as high as before.
    d.settle();
    assert_eq!(d.state().view_rect[3], bottom, "with a run kept");
}

#[test]
fn a_plot_across_labels_a_tick_every_60_pixels_or_so() {
    // The planned path's plot: 0.7 m across 340 pixels; egui_plot's base step is what 8 pixels span.
    let input = |range: f64, pixels: f64| egui_plot::GridInput {
        bounds: (-0.02, range - 0.02),
        base_step_size: range / pixels * 8.0,
    };
    let values =
        |marks: Vec<egui_plot::GridMark>| marks.iter().map(|m| (m.value * 1e6).round() / 1e6).collect::<Vec<_>>();
    assert_eq!(values(ui::x_ticks(input(0.7, 340.0))), [0.0, 0.2, 0.4, 0.6]);
    // A torque-speed chart from -600 to 600 rad/s over 380 pixels: 200 apart, 63 pixels.
    let marks = ui::x_ticks(egui_plot::GridInput { bounds: (-600.0, 600.0), base_step_size: 1200.0 / 380.0 * 8.0 });
    assert_eq!(values(marks), [-600.0, -400.0, -200.0, 0.0, 200.0, 400.0, 600.0]);
}

/// The loop-response tab on the first machines with one, two and three motors: its button measures every motor's
/// velocity loop in the background, the result arrives with the margins `sim-cli margins` prints (all stable), the
/// plots' labels show, and a click on another motor shows that one.
#[test]
fn the_loop_tab_measures_every_motor_of_three_machines() {
    let motors = |e: &sim_core::MachineEntry| (e.build)(&e.config()).unwrap().motors().len();
    for n in 1..=3 {
        let entry = MACHINES.iter().copied().find(|e| motors(e) == n).unwrap();
        let id = entry.id;
        let mut d = Driver::of(entry, "en");
        d.tab("ui-loop-tab");
        d.button_of("ui-loop-run");
        d.wait(id, |d| d.state().model.loop_response.running());
        d.wait_result(id, |d| d.state().model.loop_response.result.is_some());
        let motors = d.state().model.session.motors.len();
        let response = d.state().model.loop_response.result.as_ref().unwrap().1.clone();
        assert_eq!(response.curves.len(), motors, "{id}");
        assert!(response.margins.iter().all(|m| m.stable()), "{id}: {:?}", response.margins);
        assert!(response.curves.iter().all(|c| c.len() >= 60), "{id}");
        for key in ["ui-loop-phase-margin", "ui-loop-gain-margin", "ui-loop-open", "ui-loop-critical"] {
            let label = d.tr(key);
            d.find_where(key, |w| w.label.contains(&label) || w.value.contains(&label));
        }
        if motors > 1 {
            let other = d.tr(d.state().model.session.motors[1].key);
            let tools = d.regions()[TOOLS];
            let tab = d.find_where(&other, |w| w.label == other && w.toggled.is_some() && tools.contains_rect(w.rect));
            d.click_at(Vec2::new(tab.rect.center().x, tab.rect.center().y));
            d.wait("the second motor", |d| d.state().model.loop_response.motor == 1);
        }
    }
}

/// While the loop is measured a progress bar and a cancel button stand where the run button was; cancelled, the run
/// button is back and nothing of that measurement arrives.
#[test]
fn the_loop_measurement_shows_progress_and_is_cancelled() {
    let mut d = Driver::new();
    d.tab("ui-loop-tab");
    d.button_of("ui-loop-run");
    d.wait("some points measured", |d| d.state().model.loop_response.progress().is_some_and(|(done, _)| done > 0));
    let run = d.tr("ui-loop-run");
    assert!(!d.has(Role::Button, &run));
    let said = d.messages().len();
    d.button_of("ui-loop-cancel");
    d.wait("cancelled", |d| !d.state().model.loop_response.running());
    d.wait("the run button back", |d| d.state().model.loop_response.progress().is_none());
    assert!(d.has(Role::Button, &run));
    d.frames(60);
    assert!(d.state().model.loop_response.result.is_none() && d.messages().len() == said, "{:?}", d.messages());
}

/// How much of the 3D view the things floating on it (its controls, the timeline, the tool view) leave free, as a share
/// of its area: what they cover, each counted alone, which counts any overlap twice and so errs on the covered side.
fn view_free(d: &Driver) -> f32 {
    let view = d.regions()[4];
    let covered: f32 =
        d.state().covered.iter().map(|r| r.intersect(view)).filter(|r| r.is_positive()).map(|r| r.area()).sum();
    1.0 - covered / view.area()
}

/// At 1280 x 720, in either language, with no result and with the cycle's: every tab of either panel leaves the panels
/// at their widths (setup 270, tools 430 pixels; a tools tab widened its panel by up to 160 pixels), and the view's
/// controls start folded to one row, so that what floats on the view (controls and timeline) leaves at least 63 % of
/// it free (80 % until the cycle's bars came onto the timeline: at this size they take 45 of the view's 418 pixels).
/// Opened, they take more; folded again, as little as before.
#[test]
fn at_1280_by_720_the_panels_keep_their_widths_and_the_view_stays_free() {
    for lang in ["en", "de"] {
        let mut d = Driver::of(MACHINES[0], lang);
        d.resize(1280.0, 720.0);
        d.button_of("ui-start-cycle");
        d.wait("the timeline on the view", |d| d.state().recorded.len() > 2 && d.state().covered.len() == 2);
        // The machine is framed clear of the timeline with the cycle's bars (`OVERLAY_ROOM`).
        let (view, timeline) = (d.regions()[4], d.state().covered[1]);
        let room = view.bottom() - timeline.top();
        assert!(room > 60.0 && room <= OVERLAY_ROOM[1], "{lang}: the timeline takes {room} px");
        let setup = ["ui-motion", "ui-effects", "ui-parameters", "ui-config"];
        let tools = [
            "ui-analysis",
            "ui-effect-views",
            "ui-search",
            "ui-design",
            "ui-path",
            "ui-trace",
            "ui-sweep-tab",
            "ui-tuning",
            "ui-runs",
            "ui-views",
        ];
        let mut problems = Vec::new();
        for result in [false, true] {
            if result {
                d.tab("ui-analysis");
                let label = d.tr("ui-analysis-run-cycle");
                let tools = d.regions()[TOOLS];
                let run = d.find_where("run the cycle", |w| {
                    w.role == Role::Button && w.label == label && tools.contains_rect(w.rect)
                });
                d.click_at(Vec2::new(run.rect.center().x, run.rect.center().y));
                d.wait_result("the cycle's result", |d| d.state().model.cycle_report.is_some());
            }
            for (s, t) in setup.iter().cycle().zip(&tools) {
                d.tab(s);
                d.tab(t);
                let [_, left, right, _, _] = d.regions();
                let free = view_free(&d);
                if (left.width() - 270.0).abs() > 0.5 || (right.width() - 430.0).abs() > 0.5 || free < 0.63 {
                    problems.push(format!(
                        "{lang} {s} {t} result {result}: setup {} tools {} free {free:.2}",
                        left.width(),
                        right.width()
                    ));
                }
            }
        }
        assert!(problems.is_empty(), "{}", problems.join("\n"));
        let folded = view_free(&d);
        d.button_of("ui-view-more");
        d.find(Role::CheckBox, &d.tr("ui-view-xray"));
        d.settle();
        assert!(view_free(&d) < folded - 0.05, "{lang}: opened, {} free; folded, {folded}", view_free(&d));
        d.button_of("ui-view-less");
        d.settle();
        assert!((view_free(&d) - folded).abs() < 1e-3, "{lang}: folded again, {} free", view_free(&d));
    }
}

/// A wheel drawn upright has the cylinder mesh's axis (Bevy's y) along the scene's depth (Bevy's z); laid flat
/// (`Part::lay_flat`), along the scene's z, Bevy's y; a turned spoke laid flat turns about that axis, from +x towards
/// the scene's +y (Bevy's -z): a quarter turn takes its long side to Bevy's -z.
#[test]
fn a_wheel_laid_flat_faces_up() {
    let wheel = Part::new("idler", Shape::Cylinder { radius: 0.1, length: 0.03 }, [0.0; 3], [0.5; 3]);
    let axis = |part: &Part| part_transform(part).rotation * Vec3::Y;
    assert!(axis(&wheel).abs().abs_diff_eq(Vec3::Z, 1e-6), "{}", axis(&wheel));
    let mut flat = wheel.clone();
    flat.lay_flat();
    assert!(axis(&flat).abs().abs_diff_eq(Vec3::Y, 1e-6), "{}", axis(&flat));
    let mut spoke = Part::new("idler-bar", Shape::Box { size: [0.2, 0.004, 0.02] }, [0.0; 3], [0.9; 3])
        .turned(std::f64::consts::FRAC_PI_2);
    spoke.lay_flat();
    let long = part_transform(&spoke).rotation * Vec3::X;
    assert!(long.abs_diff_eq(Vec3::NEG_Z, 1e-6), "{long}");
}

/// A message raised by anything (a file that could not be opened, a failed job) is on screen whichever setup tab or
/// tool tab is open, once and not once per tab; Clear takes it away. It was drawn in the Motion tab only.
#[test]
fn a_message_is_on_screen_on_every_tab() {
    let mut d = Driver::new();
    d.state_mut().model.messages.push(("ui-config-saved", "somewhere.toml".into()));
    let shown = d.state().model.tr.tr_arg("ui-config-saved", "somewhere.toml").to_string();
    for tab in ["ui-motion", "ui-effects", "ui-parameters", "ui-config", "ui-path"] {
        d.tab(tab);
        d.find_where(&format!("the message on {tab}"), |w| w.role == Role::Label && w.value == shown);
        let count = d.widgets().iter().filter(|w| w.role == Role::Label && w.value == shown).count();
        assert_eq!(count, 1, "{tab}");
    }
    d.button_of("ui-clear");
    d.wait("the messages cleared", |d| d.state().model.messages.is_empty());
}

/// A change to a value of the config is some `set_param` away, as a drag makes it.
fn edit_a_parameter(d: &mut Driver) -> (String, f64, f64) {
    let (path, old) = some_parameter(d);
    let new = old * 1.1;
    d.state_mut().model.set_param(&path, toml::Value::Float(new));
    d.wait("the edit marked", |d| d.state().model.dirty());
    (path, old, new)
}

/// The undo and redo buttons and Ctrl+Z, Ctrl+Y and Ctrl+Shift+Z take an edit back and do it again, and the mark
/// "modified" shows while the config differs from what it came from.
#[test]
fn undo_and_redo_by_the_buttons_and_the_keys() {
    let mut d = Driver::new();
    let modified = d.tr("ui-modified");
    assert!(!d.state().model.dirty() && !d.widgets().iter().any(|w| w.value == modified));
    let (path, old, new) = edit_a_parameter(&mut d);
    d.find_where("the mark of edits", |w| w.role == Role::Label && w.value == modified);
    let at = |d: &Driver| d.state().model.config.f64(&path).ok();
    d.button_of("ui-undo");
    d.wait("undone by the button", |d| at(d) == Some(old));
    assert!(!d.state().model.dirty(), "back at what it came from");
    d.eventually("the mark gone", |d| {
        if d.widgets().iter().all(|w| w.value != modified) { Ok(()) } else { Err("still there".into()) }
    });
    d.button_of("ui-redo");
    d.wait("redone by the button", |d| at(d) == Some(new));
    let control = |d: &mut Driver, down| d.hold(CTRL.0, CTRL.1, down);
    control(&mut d, true);
    d.key(KeyCode::KeyZ, Key::Character("z".into()));
    control(&mut d, false);
    d.wait("undone by Ctrl+Z", |d| at(d) == Some(old));
    control(&mut d, true);
    d.key(KeyCode::KeyY, Key::Character("y".into()));
    control(&mut d, false);
    d.wait("redone by Ctrl+Y", |d| at(d) == Some(new));
    control(&mut d, true);
    d.key(KeyCode::KeyZ, Key::Character("z".into()));
    d.wait("undone again", |d| at(d) == Some(old));
    d.hold(KeyCode::ShiftLeft, Key::Shift, true);
    d.key(KeyCode::KeyZ, Key::Character("Z".into()));
    d.hold(KeyCode::ShiftLeft, Key::Shift, false);
    control(&mut d, false);
    d.wait("redone by Ctrl+Shift+Z", |d| at(d) == Some(new));
}

/// Switching the machine over edits asks first: Cancel keeps the machine and the edits, Discard switches, Save writes
/// the config to the file the field names and then switches.
#[test]
fn switching_the_machine_over_edits_asks_first() {
    let mut d = Driver::new();
    let (path, _, new) = edit_a_parameter(&mut d);
    let (machine, other) = (d.tr(MACHINES[0].key), d.tr(MACHINES[1].key));
    pick(&mut d, &machine, &other);
    d.wait("the question", |d| d.state().ask.is_some());
    let save = d.tr("ui-unsaved-save");
    d.find(Role::Button, &save);
    d.frames(5);
    assert_eq!(d.state().model.entry.id, MACHINES[0].id, "not switched before the answer");
    d.button_of("ui-unsaved-cancel");
    d.wait("the question gone", |d| d.state().ask.is_none());
    d.frames(5);
    assert_eq!((d.state().model.entry.id, d.state().model.config.f64(&path).ok()), (MACHINES[0].id, Some(new)));
    // Save: to a file of the field's.
    let file = std::env::temp_dir().join(format!("window-unsaved-{}.toml", std::process::id()));
    d.state_mut().model.inputs.config_file = file.display().to_string();
    pick(&mut d, &machine, &other);
    d.button_of("ui-unsaved-save");
    d.wait("the other machine", |d| d.state().model.entry.id == MACHINES[1].id);
    let saved = sim_core::Config::parse(&std::fs::read_to_string(&file).unwrap()).unwrap();
    assert_eq!(saved.f64(&path).unwrap(), new);
    // Discard: back on the first machine with edits, then away from them.
    pick(&mut d, &other, &machine);
    d.wait("the first machine", |d| d.state().model.entry.id == MACHINES[0].id);
    edit_a_parameter(&mut d);
    pick(&mut d, &machine, &other);
    d.button_of("ui-unsaved-discard");
    d.wait("the other machine again", |d| d.state().model.entry.id == MACHINES[1].id);
    assert!(!d.state().model.dirty());
}

/// Closing the window over edits asks first (and does not close it); Cancel goes on, Discard ends the app. Without edits
/// it ends at once, as `closing_the_window_during_an_analysis_does_not_hang` has it.
#[test]
fn closing_the_window_over_edits_asks_first() {
    let mut d = Driver::new();
    edit_a_parameter(&mut d);
    let window = d.window;
    d.send(bevy::window::WindowCloseRequested { window });
    d.wait("the question", |d| d.state().ask.is_some());
    d.frames(5);
    assert!(d.app.should_exit().is_none());
    d.button_of("ui-unsaved-cancel");
    d.wait("the question gone", |d| d.state().ask.is_none());
    d.frames(5);
    assert!(d.app.should_exit().is_none());
    d.send(bevy::window::WindowCloseRequested { window });
    d.button_of("ui-unsaved-discard");
    d.wait("the app exits", |d| d.app.should_exit().is_some());
}

/// Opening a config over edits asks first, with the file typed in the field: Cancel keeps the edits and the old file;
/// Save writes the file the config was last opened from (not the one typed, which is then opened as it was); Discard
/// opens at once. (The button with the file dialog takes the same road: it only names the file another way.)
#[test]
fn opening_a_file_over_edits_asks_first() {
    let mut d = Driver::new();
    d.tab("ui-config");
    let dir = std::env::temp_dir();
    let [old, next] = ["old", "next"].map(|n| dir.join(format!("window-open-{n}-{}.toml", std::process::id())));
    let text = d.state().model.entry.default_config;
    std::fs::write(&old, text).unwrap();
    std::fs::write(&next, text).unwrap();
    let (old, next) = (old.display().to_string(), next.display().to_string());
    let (path, _, new) = edit_a_parameter(&mut d);
    // The config stands for the old file; another path is typed in the field.
    d.state_mut().model.file = old.clone();
    d.state_mut().model.inputs.config_file = next.clone();
    d.button_of("ui-config-open");
    d.wait("the question", |d| d.state().ask.is_some());
    d.frames(5);
    assert_eq!(d.state().model.file, old, "not opened before the answer");
    d.button_of("ui-unsaved-cancel");
    d.wait("the question gone", |d| d.state().ask.is_none());
    d.frames(5);
    let model = &d.state().model;
    assert_eq!((model.file.as_str(), model.config.f64(&path).ok()), (old.as_str(), Some(new)));
    assert!(model.dirty());
    // Save: the old file takes the edits, the one typed stays as it is, and is opened.
    d.button_of("ui-config-open");
    d.wait("the question again", |d| d.state().ask.is_some());
    // The Config tab has a Save button too: the question's is the one outside the setup panel.
    let label = d.tr("ui-unsaved-save");
    let panel: Vec<_> = d.in_region(SETUP, Role::Button).into_iter().map(|w| w.rect).collect();
    let save =
        d.widgets().into_iter().find(|w| w.label == label && !panel.contains(&w.rect)).expect("the question's Save");
    d.click_at(Vec2::new(save.rect.center().x, save.rect.center().y));
    d.wait("the file typed opened", |d| d.state().model.file == next);
    let saved = sim_core::Config::parse(&std::fs::read_to_string(&old).unwrap()).unwrap();
    assert_eq!(saved.f64(&path).unwrap(), new, "the old file has the edits");
    assert_eq!(std::fs::read_to_string(&next).unwrap(), text, "the file to open was written over");
    assert!(!d.state().model.dirty() && d.state().model.config.f64(&path).unwrap() != new);
    assert_eq!(d.state().model.inputs.config_file, next);
    // Discard: opens the file typed, the old one stays as saved.
    edit_a_parameter(&mut d);
    d.state_mut().model.inputs.config_file = old.clone();
    d.button_of("ui-config-open");
    d.wait("the question a third time", |d| d.state().ask.is_some());
    d.button_of("ui-unsaved-discard");
    d.wait("the old file opened", |d| d.state().model.file == old && !d.state().model.dirty());
    assert_eq!(std::fs::read_to_string(&next).unwrap(), text, "the discarded edits were saved");
    assert_eq!(d.state().model.config.f64(&path).unwrap(), new, "the saved file's value");
}

/// A JSON machine file is remembered for the next start: the settings hold its path, `restore` opens it again, and
/// Save (also the one the question over edits asks for) does not take it as the place to write TOML.
#[test]
fn a_json_machine_file_is_remembered_between_starts() {
    fn json(value: &toml::Value) -> String {
        match value {
            toml::Value::Table(t) => {
                let items: Vec<String> =
                    t.iter().map(|(k, v)| format!("{}:{}", json(&k.as_str().into()), json(v))).collect();
                format!("{{{}}}", items.join(","))
            }
            toml::Value::Array(a) => format!("[{}]", a.iter().map(json).collect::<Vec<_>>().join(",")),
            toml::Value::String(s) => format!("{s:?}"),
            other => other.to_string(),
        }
    }
    let shipped = concat!(env!("CARGO_MANIFEST_DIR"), "/../../machines/h-bot.toml");
    let table: toml::Table = std::fs::read_to_string(shipped).unwrap().parse().unwrap();
    let file = std::env::temp_dir().join(format!("window-machine-{}.json", std::process::id()));
    std::fs::write(&file, json(&toml::Value::Table(table))).unwrap();
    let file = file.display().to_string();
    let mut d = Driver::new();
    d.state_mut().model.open_config(&file);
    let model = &d.state().model;
    assert_eq!((model.entry.id, model.file.as_str()), ("h-bot", file.as_str()), "{:?}", model.messages);
    assert_eq!(model.inputs.config_file, "", "Save would write TOML over the JSON file");
    assert_eq!(model.save_target(), None);
    // The dialog Save then asks with starts beside it, as TOML; with no file, nowhere (not at the field's file).
    assert_eq!(model.save_suggestion(), file.replace(".json", ".toml"));
    assert_eq!(Model::new(MACHINES[0], "en").save_suggestion(), "");
    let stored = settings_of(d.state());
    assert_eq!(stored.config_file.as_deref(), Some(file.as_str()));
    // The next start: another machine shown, the file opened over it.
    let again = restore(&stored, "en");
    assert_eq!((again.entry.id, again.file.as_str()), ("h-bot", file.as_str()), "{:?}", again.messages);
    assert!(!again.dirty());
}

/// A settings file the app could not read (a typo) or of another version is the user's: it is not overwritten with
/// defaults a moment after the start (as `main` wires it); and a remembered config file that is only missing is not
/// forgotten by the next save, until another machine is picked.
#[test]
fn an_unreadable_settings_file_is_left_alone_and_a_missing_config_file_stays_remembered() {
    let dir = std::env::temp_dir().join(format!("window-settings-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    for (name, text) in
        [("typo.toml", "version = 1\nlanguage = \"de\n"), ("other.toml", "version = 99\nlang = \"de\"\n")]
    {
        let path = dir.join(name);
        std::fs::write(&path, text).unwrap();
        let (stored, note) = settings::load(&path);
        let mut d = Driver::new();
        d.app.insert_resource(settings_file_of(path.clone(), &stored, note.as_ref()));
        d.frames(30);
        assert_eq!(std::fs::read_to_string(&path).unwrap(), text, "{name}");
    }
    let readable = dir.join("ok.toml");
    let gone = Settings { config_file: Some("//share/m.toml".into()), ..Settings::default() };
    let mut d = Driver::new();
    d.app.insert_resource(settings_file_of(readable.clone(), &gone, None));
    d.frames(30);
    let saved = settings::load(&readable).0;
    assert_eq!(saved.config_file.as_deref(), Some("//share/m.toml"));
    // Another machine picked: it is what the next start shows, the missing file is forgotten, also when the default
    // machine is picked again.
    let other = MACHINES[MACHINES.len() - 1];
    d.state_mut().model.set_machine(other);
    d.frames(30);
    let saved = settings::load(&readable).0;
    assert_eq!((saved.config_file.as_deref(), saved.machine.as_deref()), (None, Some(other.id)));
    d.state_mut().model.set_machine(MACHINES[0]);
    d.frames(30);
    assert_eq!(settings::load(&readable).0.config_file.as_deref(), None);
}

/// `--set` at the start keeps the file the config was opened from (`--machine-file`, or the one of the last start), so
/// that the next start opens it again.
#[test]
fn values_set_at_the_start_keep_the_file_opened() {
    let mut model = Model::new(MACHINES[0], "en");
    let file = std::env::temp_dir().join(format!("window-set-{}.toml", std::process::id()));
    std::fs::write(&file, model.entry.default_config).unwrap();
    let file = file.display().to_string();
    model.open_config(&file);
    let (path, value) = model.config.leaves().into_iter().find_map(|(p, v)| v.as_float().map(|f| (p, f))).unwrap();
    model.set_at_start(&[format!("{path} = {value:?}")]).unwrap();
    assert_eq!((model.file.as_str(), model.inputs.config_file.as_str()), (file.as_str(), file.as_str()));
}

/// The filter narrows the parameters to those whose label or dotted path hold it: with a path typed, its group is
/// there and another is not.
#[test]
fn the_parameter_filter_narrows_the_list() {
    let mut d = Driver::new();
    d.tab("ui-parameters");
    let (path, _) = some_parameter(&d);
    let groups = d.state().model.param_groups();
    let own = groups.iter().find(|g| g.params.iter().any(|(p, ..)| *p == path)).unwrap();
    let other = groups.iter().find(|g| g.key != own.key).expect("a second group");
    let (own, other) = (d.tr(&own.key), d.tr(&other.key));
    d.find(Role::Button, &other);
    let fields = d.in_region(SETUP, Role::TextInput);
    d.type_into(fields[1].rect, &path.to_uppercase());
    d.wait("the filter typed", |d| d.state().model.inputs.param_filter == path.to_uppercase());
    d.eventually("only the group with the match", |d| {
        let (has_own, has_other) = (d.has(Role::Button, &own), d.has(Role::Button, &other));
        if has_own && !has_other { Ok(()) } else { Err(format!("own {has_own}, other {has_other}")) }
    });
}

/// The catalogue list of a part names the articles; picking one puts it in the field, which stays typeable.
#[test]
fn a_motor_is_picked_from_the_catalogue_list() {
    let mut d = Driver::new();
    d.tab("ui-config");
    let supply = d.state().model.inputs.parts[1].clone();
    let first = sim_components::catalog::motor_articles_for(&supply)[0];
    let list = d.in_region(SETUP, Role::ComboBox).into_iter().next().expect("the motor's list");
    d.click_at(Vec2::new(list.rect.center().x, list.rect.center().y));
    d.click(Role::Button, first);
    d.wait("the article in the field", |d| d.state().model.inputs.parts[0] == first);
}

/// The belt has a catalogue list too (it had none): the fifth of the parts' lists, from the top, names the belts by
/// profile and width; a name picked lands in the field.
#[test]
fn a_belt_is_picked_from_the_catalogue_list() {
    let mut d = Driver::new();
    d.tab("ui-config");
    // Tall enough for all five lists at once.
    d.resize(1280.0, 1100.0);
    d.settle();
    // The first: the list scrolls after a dozen, and a row out of sight cannot be clicked.
    let belt = sim_components::catalog::belt_names()[0].clone();
    let lists = d.in_region(SETUP, Role::ComboBox);
    let list = lists.get(4).expect("the belt's list");
    d.click_at(Vec2::new(list.rect.center().x, list.rect.center().y));
    d.click(Role::Button, &belt);
    d.wait("the belt in the field", |d| d.state().model.inputs.parts[4] == belt);
}

/// The search tab's other parts: every pulley bearing of the catalogue tried on the cycle; the first of those that pass,
/// taken over with its button, is named in the config, in its field and in the parts list. A part the machine has no
/// place for has no field.
#[test]
fn a_bearing_is_searched_and_taken_over() {
    use sim_app::search_views::ViewJob;
    let mut d = Driver::new();
    let at = |kind: &str| sim_app::model::PARTS.iter().position(|k| *k == kind).unwrap();
    d.tab("ui-search");
    let model = &mut d.state_mut().model;
    model.views.start(ViewJob::Elements("bearing"), model.entry, &model.config, &model.inputs);
    d.wait_result("the bearings", |d| d.state().model.views.elements.is_some());
    let (_, kind, found) = d.state().model.views.elements.clone().unwrap();
    assert!(kind == "bearing" && found[0].passes(), "{:?}", found[0].tightest());
    d.settle();
    press(&mut d, "ui-take-over");
    d.wait("the bearing in the field", |d| d.state().model.inputs.parts[at("bearing")] == found[0].name);
    assert!(d.state().model.parts().iter().any(|p| p.kind == "bearing" && p.name == found[0].name));
    d.tab("ui-config");
    let [bearing, valve] = ["ui-parts-bearing", "ui-parts-valve"].map(|key| d.tr(key));
    d.find_where(&bearing, |w| w.role == Role::Label && w.value == bearing);
    assert!(!d.widgets().iter().any(|w| w.role == Role::Label && w.value == valve));
}

/// The aids of the 3D view switch on from its controls, each to its own overlay: the triad, the grid, the travel limits
/// and the parallel camera. The parallel camera is Bevy's orthographic projection with the occlusion pass off, and
/// back to perspective with it on when switched off again; the travel limits have lines to draw on the default machine.
#[test]
fn the_views_aids_switch_on_from_its_controls() {
    let mut d = Driver::new();
    d.state_mut().overlays.controls = true;
    d.settle();
    let projection = |d: &mut Driver| {
        let world = d.app.world_mut();
        let (projection, occlusion) = world
            .query_filtered::<(&Projection, Has<bevy::pbr::ScreenSpaceAmbientOcclusion>), With<WorldCamera>>()
            .single(world)
            .unwrap();
        (matches!(projection, Projection::Orthographic(_)), occlusion)
    };
    assert_eq!(projection(&mut d), (false, true));
    assert!(!d.state().model.session.travel.is_empty(), "the default machine maps its axes into the scene");
    type Switch = fn(&ui::Overlays) -> bool;
    let aids: [(&str, Switch); 4] = [
        ("ui-view-triad", |o| o.triad),
        ("ui-view-grid", |o| o.grid),
        ("ui-view-travel", |o| o.travel),
        ("ui-view-ortho", |o| o.ortho),
    ];
    for (key, on) in aids {
        let label = d.tr(key);
        assert!(!on(&d.state().overlays), "{key} starts off");
        d.click(Role::CheckBox, &label);
        d.wait(&format!("{key} on"), |d| on(&d.state().overlays));
        d.click(Role::CheckBox, &label);
        d.wait(&format!("{key} off"), |d| !on(&d.state().overlays));
    }
    // The parallel camera, left on: the projection follows within a frame or two, and the zoom (the orbit's distance)
    // sets its height of view, the same as perspective has at the target.
    d.state_mut().overlays.ortho = true;
    d.frames(3);
    assert_eq!(projection(&mut d), (true, false));
    // The machine is framed anew for it, and the camera glides there.
    d.camera_still();
    let distance = d.state().orbit.distance;
    let scaling =
        d.app.world_mut().query_filtered::<&Projection, With<WorldCamera>>().single(d.app.world()).map(|p| match p {
            Projection::Orthographic(o) => o.scaling_mode,
            _ => ScalingMode::WindowSize,
        });
    let expected = 2.0 * distance * std::f32::consts::FRAC_PI_8.tan();
    assert!(
        matches!(scaling, Ok(ScalingMode::FixedVertical { viewport_height }) if (viewport_height - expected).abs() < 1e-4),
        "{scaling:?}, expected a height of {expected}"
    );
    d.state_mut().overlays.ortho = false;
    d.frames(3);
    assert_eq!(projection(&mut d), (false, true));
}

/// Bevy's shaders are the ones `look::mend_shaders` knows: once the app has started, one works out a brushed metal's grain and
/// how rough it is by how it bends within a pixel; the one that smooths edges finds them by how the eye sees them.
#[test]
fn bevys_shaders_are_mended() {
    let mut d = Driver::new();
    // Bevy loads this one only where there is a graphics card.
    let smaa: Handle<Shader> =
        d.app.world().resource::<AssetServer>().load("embedded://bevy_anti_alias/smaa/smaa.wesl");
    d.wait("the shader", |d| d.app.world().resource::<Assets<Shader>>().contains(&smaa));
    d.frames(2);
    let shaders = d.app.world().resource::<Assets<Shader>>();
    let of = |name| shaders.iter().find(|(_, s)| s.path.ends_with(name)).expect("Bevy's shader").1.source.as_str();
    assert_eq!(of("smaa.wesl").matches("= luma(textureSample(").count(), 7);
    let source = of("pbr_fragment.wesl");
    assert!(source.contains("let bends = "), "what bends within a pixel");
    assert!(source.contains("(LOAD_PREPASS_NORMALS && !STANDARD_MATERIAL_ANISOTROPY)"));
    assert!(!source.contains("PBR_ANISOTROPY_TEXTURE_SUPPORTED &&"));
}

/// Hall, cabinet and person appear when switched on and go again. The fence's switch starts the safety study, and the fence
/// comes with its distance: 2 m high, all round what the machine reaches. None of it is in the machine's parts.
#[test]
fn what_stands_round_the_machine_is_switched_on() {
    let mut d = Driver::new();
    d.state_mut().overlays.controls = true;
    d.settle();
    let around = |d: &mut Driver| d.app.world_mut().query::<&hall::Around>().iter(d.app.world()).count();
    let parts = d.state().parts.len();
    assert_eq!(around(&mut d), 0, "all start off");
    for key in ["ui-view-hall", "ui-view-cabinet", "ui-view-person"] {
        let label = d.tr(key);
        d.click(Role::CheckBox, &label);
        d.frames(3);
        assert!(around(&mut d) > 0, "{key}");
        d.click(Role::CheckBox, &label);
        d.frames(3);
        assert_eq!(around(&mut d), 0, "{key} off again");
    }
    let label = d.tr("ui-view-fence");
    d.click(Role::CheckBox, &label);
    d.frames(1);
    assert_eq!(around(&mut d), 0, "no fence without its distance");
    d.wait_result("the safety study", |d| hall::distance(&d.state().model).is_some());
    d.frames(3);
    assert!(around(&mut d) > 0);
    // Another config has another distance: the fence goes until that is worked out.
    let (key, value, other) = edit_a_parameter(&mut d);
    assert_ne!(value, other, "{key}");
    d.wait("the fence gone", |d| hall::distance(&d.state().model).is_none());
    d.frames(3);
    assert_eq!(around(&mut d), 0);
    assert_eq!(d.state().parts.len(), parts);
}

/// The motor the config names is drawn from the user's folder of makers' files, found by its order number: here a 1FK2104 as
/// its data sheet has it (shaft 19 x 40 mm, flange 80 mm), of blocks, in mm. By hand: laid by the catalogue's shaft, its
/// flange's face is at the drawn motor's end, half its length from its middle. Without the folder the simple shape is back;
/// a block without that shaft is refused and said so.
#[test]
fn a_makers_file_is_drawn_for_the_motor_the_config_names() {
    let block = |low: [f32; 3], high: [f32; 3]| {
        let corner = move |i: usize| [[low, high][i & 1][0], [low, high][i >> 1 & 1][1], [low, high][i >> 2][2]];
        let faces = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
        faces.map(|[a, b, c, d]| [[a, b, c], [a, c, d]]).concat().into_iter().map(move |t| t.map(corner))
    };
    let stl = |triangles: Vec<[[f32; 3]; 3]>| {
        let mut out = vec![0u8; 80];
        out.extend((triangles.len() as u32).to_le_bytes());
        for triangle in triangles {
            out.extend([0u8; 12]);
            out.extend(triangle.as_flattened().iter().flat_map(|v| v.to_le_bytes()));
            out.extend([0u8; 2]);
        }
        out
    };
    let housing = || block([-40.0, -40.0, -150.0], [40.0, 40.0, 0.0]);
    let whole = stl(block([-9.5, -9.5, 0.0], [9.5, 9.5, 40.0]).chain(housing()).collect());
    let root = std::env::temp_dir().join(format!("sim-app-makers-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&root);
    std::fs::create_dir_all(root.join("siemens")).unwrap();
    let supply = Model::new(MACHINES[0], "en").inputs.parts[1].clone();
    let mut articles = sim_components::catalog::motor_articles_for(&supply).into_iter();
    let article = articles.find(|a| a.starts_with("1FK2104")).expect("the motor in the catalogue");
    let file = root.join(format!("siemens/{article} 3D.stl"));
    std::fs::write(&file, whole).unwrap();
    let mut d = Driver::new();
    let cad = |d: &mut Driver| -> Vec<(usize, Vec3)> {
        let world = d.app.world_mut();
        world.query::<&CadPart>().iter(world).map(|c| (c.0, c.1.transform_point(Vec3::ZERO))).collect()
    };
    d.state_mut().model.set_value(&format!("parts.motor = \"{article}\""));
    let folder = root.to_string_lossy().into_owned();
    d.state_mut().cad_files.look_in(Some(&folder));
    d.eventually("the motors drawn from the file", |d| {
        let drawn = cad(d);
        let motors = d.state().drawn.parts.iter().filter(|p| p.id == "motor").count();
        if drawn.len() == motors {
            Ok(())
        } else {
            Err(format!("{drawn:?} of {motors}, {:?}", d.state().model.messages))
        }
    });
    for (index, flange) in cad(&mut d) {
        let part = d.state().drawn.parts[index].clone();
        let expected = Vec3::Z * look::size_of(&part).z / 2.0;
        assert_eq!(part.id, "motor");
        assert!(flange.distance(expected) < 1e-4, "{flange}, expected {expected}");
    }
    d.state_mut().cad_files.look_in(None);
    d.wait("the simple shapes", |d| d.state().cad_files.library.is_none());
    d.frames(3);
    assert!(cad(&mut d).is_empty());
    // Another part's file under the same name.
    std::fs::write(&file, stl(housing().collect())).unwrap();
    let mut d = Driver::new();
    d.state_mut().model.set_value(&format!("parts.motor = \"{article}\""));
    d.state_mut().cad_files.look_in(Some(&folder));
    d.wait("its refusal", |d| d.messages().contains(&"ui-cad-unfit"));
    assert!(cad(&mut d).is_empty());
    std::fs::remove_dir_all(&root).unwrap();
}

/// Each axis's travel is a line through the scene from its lower limit to its upper one, from the machine's own
/// `scene_point`, so that no machine is named: on the default machine, every line has ends that are apart.
#[test]
fn the_travel_limits_are_lines_between_the_axes_ends() {
    let entry = MACHINES[0];
    let session = Session::start(entry, &entry.config()).unwrap();
    assert!(!session.travel.is_empty());
    for (i, line) in &session.travel {
        let axis = &session.axes[*i];
        assert!(axis.max > axis.min && line.len() >= 2, "{}", axis.id);
        let (first, last) = (line[0], line[line.len() - 1]);
        let apart = (0..3).map(|c| (last[c] - first[c]).powi(2)).sum::<f64>().sqrt();
        assert!(apart > 1e-3, "{}: the ends of its travel are {apart} m apart", axis.id);
    }
}

/// The grid's cells are 1, 2 or 5 times a power of ten, about a tenth of the floor across.
#[test]
fn the_grids_cells_have_a_round_size() {
    for (width, step) in [(10.0, 1.0), (2.0, 0.2), (1.0, 0.1), (0.5, 0.05), (4.0, 0.5), (30.0, 5.0), (7.3, 1.0)] {
        let got = ui::nice_spacing(width);
        assert!((got - step).abs() < 1e-5, "{width} m across: cells of {got} m, expected {step}");
    }
}

/// The view's quality is picked from its controls and kept in the settings; what is worked out from the picture comes and
/// goes with it: at low neither the shade in corners nor the glow nor a mirror, at high all of them.
#[test]
fn the_views_quality_is_picked_kept_and_put_in_place() {
    let mut d = Driver::new();
    d.state_mut().overlays.controls = true;
    d.settle();
    let drawn = |d: &mut Driver| {
        let world = d.app.world_mut();
        let (shade, glow) = world
            .query_filtered::<(Has<bevy::pbr::ScreenSpaceAmbientOcclusion>, Has<Bloom>), With<WorldCamera>>()
            .single(world)
            .unwrap();
        let mirror = world.query_filtered::<&Camera, With<stage::Mirror>>().single(world).unwrap();
        (shade, glow, mirror.is_active)
    };
    assert_eq!(settings_of(d.state()).quality.as_deref(), Some("medium"));
    for (quality, expected) in [
        (Quality::Low, (false, false, false)),
        (Quality::High, (true, true, true)),
        (Quality::Medium, (true, true, false)),
    ] {
        let label = d.tr(&format!("ui-view-quality-{}", quality.id()));
        let picked = d.tr(&format!("ui-view-quality-{}", d.state().overlays.quality.id()));
        let shown = format!("{}: {picked}", d.tr("ui-view-quality"));
        pick(&mut d, &shown, &label);
        d.wait(&format!("{label} picked"), |d| d.state().overlays.quality == quality);
        d.frames(3);
        assert_eq!(drawn(&mut d), expected, "{label}");
        // On high the view is drawn at one and a half times its size, and its lines as much wider to look the same.
        let larger = if quality == Quality::High { 1.5 } else { 1.0 };
        let world = d.app.world_mut();
        let RenderTarget::Image(picture) =
            world.query_filtered::<&RenderTarget, With<WorldCamera>>().single(world).unwrap().clone()
        else {
            panic!("the view is drawn into the window")
        };
        assert_eq!(world.resource::<GizmoConfigStore>().config::<PathGizmos>().0.line.width, 5.0 * larger, "{label}");
        let size = world.resource::<Assets<Image>>().get(&picture.handle).unwrap().size().as_vec2();
        let [left, top, right, bottom] = d.state().view_rect;
        assert!((size - larger * Vec2::new(right - left, bottom - top)).abs().max_element() < 1.0, "{label}: {size}");
        assert_eq!(settings_of(d.state()).quality.as_deref(), Some(quality.id()));
    }
}

/// The compared run is drawn part for part, see-through and behind the machine where the two stand in the same place.
#[test]
fn the_compared_run_is_drawn_behind_the_machine() {
    let mut d = Driver::new();
    d.settle();
    start_ghost(&mut d.state_mut(), Other::Effect("effects.belt_stretch".into()));
    d.wait("the ghost", |d| !d.state().ghost_parts.is_empty());
    assert_eq!(d.state().ghost_parts.len(), d.state().ghost.as_ref().unwrap().scene.parts.len());
    let world = d.app.world_mut();
    let ghosts: Vec<_> = world
        .query_filtered::<&MeshMaterial3d<StandardMaterial>, With<GhostPart>>()
        .iter(world)
        .map(|m| m.0.clone())
        .collect();
    let materials = world.resource::<Assets<StandardMaterial>>();
    assert!(!ghosts.is_empty());
    for ghost in ghosts.iter().map(|g| materials.get(g).unwrap()) {
        assert!(ghost.depth_bias < 0.0 && ghost.alpha_mode == AlphaMode::Blend, "{ghost:?}");
    }
    // The solids themselves, where a plain box has 24 corners: a motor has its ribs.
    let shapes: Vec<_> = world.query_filtered::<&Mesh3d, With<GhostPart>>().iter(world).map(|m| m.0.clone()).collect();
    let meshes = world.resource::<Assets<Mesh>>();
    let corners = |shape: &Handle<Mesh>| meshes.get(shape).unwrap().count_vertices();
    assert!(shapes.iter().filter(|s| corners(s) > 24).count() > shapes.len() / 4, "{} solids", shapes.len());
}

/// A second run with a value it had already is the same run: started at another time, on another thread, its tool is where
/// the machine's is, all through the cycle. Without the speed feedforward it lags by v / kv: at X's 0.8 m/s and 45 1/s
/// that is 0.8 / 45 = 17.8 mm.
#[test]
fn the_compared_run_goes_in_step_with_the_machine() {
    let mut d = Driver::new();
    d.settle();
    let apart = |d: &Driver| {
        let state = d.state();
        state.ghost.as_ref().and_then(|g| g.apart(&state.model.track, state.timeline, state.now))
    };
    let furthest = |d: &mut Driver, value: &str| {
        end_ghost(&mut d.state_mut());
        start_ghost(&mut d.state_mut(), Other::Value(value.into()));
        d.wait("the other run", |d| d.state().ghost.is_some());
        if !d.state().model.track.cycling() {
            // As one begun before the other run was there and told of only now: it runs it by itself.
            d.state_mut().model.command(Command::StartCycle);
        }
        d.eventually("both at the same place of the cycle", |d| {
            let found = apart(d).is_some();
            let ghost = d.state().ghost.as_ref().map(|g| (g.matched, g.ahead, g.scene.time)).unwrap();
            let seen = (ghost, d.state().now, d.state().model.scene.time, &d.state().model.messages);
            if found && ghost.0.is_some_and(|m| m.1) { Ok(()) } else { Err(format!("{seen:?}")) }
        });
        // By s/v + v/a + a/j: four strokes of 0.3 m in Z of 0.88 s, two of 0.8 m in X of 1.18 s and 0.2 s of dwell, 6.1 s.
        // Each came to the cycle's first place from elsewhere, and still settles 0.1 mm from that when they are matched; the
        // position loop has it down to e^(-45 * 0.5) half a second later.
        let from = d.state().now + 0.5;
        let (mut most, until) = (0.0, from + 6.5);
        d.eventually("a whole cycle", |d| {
            most = f64::max(most, apart(d).filter(|_| d.state().now > from).unwrap_or(0.0));
            if d.state().now > until { Ok(()) } else { Err(format!("{} s", d.state().now)) }
        });
        most
    };
    let same = furthest(&mut d, "effects.velocity_feedforward = true");
    assert!(same < 2e-5, "{same} m");
    // Begun while the machine runs its cycle, it finds its place in it.
    let behind = furthest(&mut d, "effects.velocity_feedforward = false");
    assert!((behind - 0.8 / 45.0).abs() < 1e-3, "{behind} m");
}

/// What cannot be compared is said, and nothing runs: a value the config does not have, a file of another machine.
#[test]
fn what_cannot_be_compared_is_said() {
    let mut d = Driver::new();
    d.settle();
    let other = std::env::temp_dir().join(format!("compared-{}.toml", std::process::id()));
    std::fs::write(&other, MACHINES[1].default_config).unwrap();
    for (with, said) in [
        (Other::Value("drive.no_such_key = 1".into()), None),
        (Other::File(other.clone()), Some("ui-compare-other-machine")),
        (Other::Variant("gone".into()), Some("ui-compare-gone")),
    ] {
        d.state_mut().model.messages.clear();
        start_ghost(&mut d.state_mut(), with);
        d.wait("the answer", |d| d.state().ghost_job.is_none());
        assert!(d.state().ghost.is_none());
        let messages = &d.state().model.messages;
        assert!(messages.iter().any(|(key, _)| said.is_none_or(|said| *key == said)), "{messages:?} for {said:?}");
    }
    std::fs::remove_file(other).unwrap();
}

/// Round after round through the same machines leaves no more meshes, materials, pictures and entities behind than the
/// rounds before.
#[test]
fn machines_shown_and_left_leave_nothing_behind() {
    let mut d = Driver::new();
    let round = |d: &mut Driver| {
        let mut counts = Vec::new();
        for entry in MACHINES.iter().take(2) {
            switch_machine(&mut d.state_mut(), entry);
            d.wait("the machine", |d| d.state().model.entry.id == entry.id && d.state().bounds.is_some());
            start_ghost(&mut d.state_mut(), Other::Value("drive.kv_1_s = 40.0".into()));
            d.wait("the other run", |d| !d.state().ghost_parts.is_empty());
            d.frames(20);
            let world = d.app.world_mut();
            counts.push([
                world.resource::<Assets<Mesh>>().len(),
                world.resource::<Assets<StandardMaterial>>().len(),
                world.resource::<Assets<Image>>().len(),
                world.query::<&Transform>().iter(world).count(),
            ]);
            // Pictures without another run, which else is there before the first of them.
            end_ghost(&mut d.state_mut());
            d.frames(2);
        }
        counts
    };
    // The first ones fill what is kept to be used again (`look::Solids`).
    (0..3).for_each(|_| drop(round(&mut d)));
    // A machine's belt has a part more or less as it moves; one left behind each round would be three by the last two.
    let rounds: [_; 6] = std::array::from_fn(|_| round(&mut d));
    for (i, entry) in MACHINES.iter().take(2).enumerate() {
        let grown = |k: usize| rounds[4][i][k].min(rounds[5][i][k]) > rounds[0][i][k].max(rounds[1][i][k]) + 1;
        assert!(!(0..4).any(grown), "{}: {:?}", entry.id, rounds.each_ref().map(|r| r[i]));
    }
}

/// The turntable turns the camera by itself, and keeps the window awake for it; off, the view comes to rest and the
/// paused window goes idle, as it does once a view button's glide has ended.
#[test]
fn the_turntable_turns_and_the_view_comes_to_rest_without_it() {
    let mut d = Driver::new();
    d.state_mut().model.set_paused(true);
    d.camera_still();
    d.wait("the paused window at rest", |d| !moving(d.state()));
    d.state_mut().overlays.controls = true;
    d.settle();
    let label = d.tr("ui-view-turntable");
    d.click(Role::CheckBox, &label);
    let (yaw, pitch) = (d.state().orbit.yaw, d.state().orbit.pitch);
    d.wait("the camera turning", |d| (d.state().orbit.yaw - yaw).abs() > 0.02);
    assert!(moving(d.state()));
    assert_eq!(d.state().orbit.pitch, pitch);
    d.click(Role::CheckBox, &label);
    d.wait("the camera at rest", |d| !d.state().overlays.turntable && !moving(d.state()));
    d.button_of("ui-view-side");
    d.wait("the camera on its way", |d| d.state().orbit.yaw == 90f32.to_radians());
    d.wait("the camera arrived", |d| !moving(d.state()) && d.state().seen == Some(d.state().orbit));
}

/// A double click on a part brings the camera to it, one on empty space back to the whole machine.
#[test]
fn a_double_click_brings_the_camera_to_a_part_and_back() {
    let mut d = Driver::new();
    d.state_mut().model.set_paused(true);
    d.camera_still();
    let (whole, far) = (d.state().orbit.target, d.state().orbit.distance);
    // The payload's middle, or whichever part the view shows there.
    let part = d.state().model.scene.parts.iter().find(|p| p.id == "payload").cloned().expect("the default's payload");
    let at = d.on_screen(to_bevy(part.pos));
    d.click_at(at);
    d.click_at(at);
    d.wait("the camera sent to a part", |d| d.state().orbit.distance < 0.7 * far);
    let picked = d.state().panels.part.expect("a part picked");
    let on = d.state().model.scene.parts.iter().filter(|p| p.id == picked.0).nth(picked.1).cloned().unwrap();
    assert!(d.state().orbit.target.distance(part_transform(&on).translation) < 1e-3, "{picked:?}");
    d.camera_still();
    // The view's lower left, above the cycle's bars, is empty floor.
    let [left, _, _, bottom] = d.state().view_rect;
    let empty = Vec2::new(left + 12.0, bottom - 130.0);
    std::thread::sleep(std::time::Duration::from_millis(500));
    d.click_at(empty);
    d.click_at(empty);
    d.wait("the camera sent back", |d| d.state().orbit.target.distance(whole) < 1e-3);
    d.camera_still();
    assert!((d.state().orbit.distance / far - 1.0).abs() < 0.05, "{} from {far}", d.state().orbit.distance);
}

/// At a display scale of 125, 150 and 200 %, and after the window was made smaller at each: the view's picture has a
/// pixel for each of the screen's, its lines are as wide as at 100 %, the machine is framed whole, and a double click
/// finds the part drawn under the pointer.
#[test]
fn picking_and_framing_hold_at_every_display_scale_and_window_size() {
    let mut d = Driver::new();
    d.state_mut().model.set_paused(true);
    for (scale, width, height) in [
        (1.25, 1600.0, 900.0),
        (1.25, 1280.0, 720.0),
        (1.5, 1600.0, 900.0),
        (1.5, 1200.0, 760.0),
        (2.0, 1600.0, 900.0),
        (2.0, 1280.0, 720.0),
    ] {
        let case = format!("{width} x {height} at {scale}");
        let window = d.window;
        d.app.world_mut().get_mut::<Window>(window).unwrap().resolution =
            WindowResolution::new((width * scale) as u32, (height * scale) as u32).with_scale_factor_override(scale);
        let resized = WindowResized { window, width, height };
        d.send(WindowEvent::WindowResized(resized.clone()));
        d.send(resized);
        d.frames(3);
        d.state_mut().fit = true;
        d.camera_still();
        assert_eq!(corners_out_of_sight(&mut d), Vec::<Vec3>::new(), "{case}");
        let [left, top, right, bottom] = d.state().view_rect;
        assert!((right - left - (width - 700.0)).abs() < 1.0, "{case}: the view is {}", right - left);
        let world = d.app.world_mut();
        let target = world.query_filtered::<&RenderTarget, With<WorldCamera>>().single(world).unwrap().clone();
        let RenderTarget::Image(picture) = target else { panic!("the view is drawn into the window") };
        let size = world.resource::<Assets<Image>>().get(&picture.handle).unwrap().size().as_vec2();
        assert!((size - scale * Vec2::new(right - left, bottom - top)).abs().max_element() <= 1.0, "{case}: {size}");
        assert_eq!(world.resource::<GizmoConfigStore>().config::<PathGizmos>().0.line.width, 5.0 * scale, "{case}");
        let part = d.state().model.scene.parts.iter().find(|p| p.id == "payload").cloned().expect("the payload");
        let at = d.on_screen(to_bevy(part.pos));
        d.click_at(at);
        d.click_at(at);
        d.wait(&format!("{case}: the camera sent to the part"), |d| d.state().moved);
        assert_eq!(d.state().panels.part.as_ref().map(|p| p.0), Some("payload"), "{case}");
        let away = d.state().orbit.target.distance(to_bevy(part.pos));
        assert!(away < 1e-3, "{case}: {away} m off");
        // The next click is a first one again.
        std::thread::sleep(std::time::Duration::from_millis(500));
    }
}

/// Every machine's parts are drawn: each has a mesh of its own, or is a strip of a belt or cable that one mesh draws; and no
/// motor is drawn as a plain box.
#[test]
fn every_part_of_every_machine_is_drawn() {
    for entry in MACHINES {
        let session = Session::start(entry, &entry.config()).unwrap();
        let mut scene = None;
        for _ in 0..500 {
            scene = session.drain().into_iter().find_map(|e| if let Event::Scene(s, _) = e { Some(s) } else { None });
            if scene.is_some() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        let parts = scene.unwrap_or_else(|| panic!("{}: no scene", entry.id)).parts;
        let belts: usize = belt::runs(&parts).iter().chain(&lines::runs(&parts)).map(Vec::len).sum();
        let mut strips = 0;
        for part in &parts {
            let design = look::design(part, &parts);
            let pieces = look::pieces(design, look::size_of(part), part);
            strips += usize::from(pieces.is_none());
            assert!(pieces.is_none_or(|p| p.iter().any(|(_, s)| !s.is_empty())), "{}: {}", entry.id, part.id);
            if part.id == "motor" && matches!(part.shape, Shape::Cylinder { .. }) {
                assert!(matches!(design, Design::RoundMotor), "{}: {design:?}", entry.id);
            }
        }
        assert_eq!(strips, belts, "{}", entry.id);
    }
}

/// `scene.meshes_dir` is relative to the config or machine file; a part's mesh is `<id>.glb` there, and a part without
/// one (or a config without the key) is a box or a cylinder as before. A directory given absolutely does not depend on
/// where the file is. Without the key, the assets folder's meshes by the config's name (`cad_mesh`) stay in use, and
/// there are none for a config that has no file.
#[test]
fn a_configs_mesh_directory_is_relative_to_its_file_and_a_missing_mesh_leaves_the_primitive() {
    let root = std::env::temp_dir().join(format!("sim-app-meshes-{}", std::process::id()));
    let (cad, elsewhere) = (root.join("cad"), root.join("elsewhere"));
    std::fs::create_dir_all(&cad).unwrap();
    std::fs::create_dir_all(&elsewhere).unwrap();
    std::fs::write(cad.join("motor.glb"), b"glTF").unwrap();
    let file = root.join("machine.toml").to_string_lossy().into_owned();
    let source = |file: &str, dir: Option<&str>| MeshSource {
        file: file.to_string(),
        dir: dir.map(str::to_string),
        ..Default::default()
    };
    let mesh = |source: MeshSource, id: &str, nth: usize| source.mesh(id, nth).map(|found| found.file);
    let glb = Some(cad.join("motor.glb"));
    // Relative: found beside the file, by the part's id.
    assert_eq!(mesh(source(&file, Some("cad")), "motor", 0), glb);
    // A file for the second of them comes before the one for all, whatever its kind; one entry of the config before both,
    // and the one for a single part before that for all.
    std::fs::write(cad.join("motor-2.stl"), b"").unwrap();
    let second = Some(cad.join("motor-2.stl"));
    assert_eq!([0, 1, 2].map(|n| mesh(source(&file, Some("cad")), "motor", n)), [glb.clone(), second, glb.clone()]);
    let mut listed = Model::new(MACHINES[0], "en");
    listed.set_value(
        "scene.meshes = [{ part = \"motor\", file = \"a.step\" }, { part = \"motor\", number = 2, file = \"b.stl\" }]",
    );
    let entries = crate::cad_files::entries(&listed).unwrap();
    let of = |n| MeshSource { entries: entries.clone(), ..source(&file, Some("cad")) }.mesh("motor", n).unwrap();
    assert_eq!([of(0).file, of(1).file], ["a.step", "b.stl"].map(|f| root.join(f)));
    // STEP names its unit, STL is taken for mm.
    assert_eq!([of(0).place.scale.x, of(1).place.scale.x], [1.0, 1e-3]);
    // No such file for another part, no such directory, no key: no mesh, so a primitive.
    assert_eq!(mesh(source(&file, Some("cad")), "belt", 0), None);
    assert_eq!(mesh(source(&file, Some("nowhere")), "motor", 0), None);
    assert_eq!(mesh(source(&file, None), "motor", 0), None);
    // Absolute: wherever the file is.
    let absolute = cad.to_string_lossy().into_owned();
    let other = elsewhere.join("other.toml").to_string_lossy().into_owned();
    assert_eq!(mesh(source(&other, Some(&absolute)), "motor", 0), glb);
    // And the config's own value is what the window reads, a key every config takes.
    let mut model = Model::new(MACHINES[0], "en");
    assert_eq!(MeshSource::of(&model).dir, None);
    model.set_value("scene.meshes_dir = \"cad\"");
    assert_eq!(MeshSource::of(&model).dir.as_deref(), Some("cad"), "{:?}", model.messages);
    std::fs::remove_dir_all(&root).unwrap();
}

/// Typing in the config-file field does not change where the parts look for meshes (it would draw them all anew).
#[test]
fn typing_a_config_file_name_leaves_the_mesh_source_alone() {
    let mut model = Model::new(MACHINES[0], "en");
    let before = MeshSource::of(&model);
    model.inputs.config_file = "typed-but-not-opened.toml".into();
    assert_eq!(MeshSource::of(&model), before);
}

/// A window that is paused and untouched idles (reactive updates), and runs every frame while the simulation runs,
/// after an input, or while a background job is under way, whose result is only taken in by the frames. Read from the
/// update mode the window leaves in Bevy's settings, which the winit plugin reads: none is needed to see it.
#[test]
fn the_window_idles_while_paused_and_untouched_and_runs_at_full_rate_otherwise() {
    let mode = |d: &Driver| d.app.world().resource::<WinitSettings>().focused_mode;
    let idle = |m: UpdateMode| matches!(m, UpdateMode::Reactive { .. });
    assert_eq!(winit_settings(true).focused_mode, UpdateMode::Continuous);
    assert!(idle(winit_settings(false).focused_mode) && idle(winit_settings(false).unfocused_mode));
    let mut d = Driver::new();
    d.frames(1);
    assert_eq!(mode(&d), UpdateMode::Continuous, "running");
    d.button_of("ui-pause");
    d.wait("paused", |d| d.state().model.paused);
    // Right after the click it is still awake, for the tooltips and fades that follow an input.
    d.frames(1);
    assert_eq!(mode(&d), UpdateMode::Continuous, "just touched");
    d.frames(AWAKE_FRAMES as usize + 5);
    assert!(idle(mode(&d)), "paused and untouched: {:?}", mode(&d));
    // A job under way wakes it, whose answer only the frames take in.
    d.state_mut().model.run_tuning(0);
    d.frames(1);
    assert!(d.state().model.working());
    assert_eq!(mode(&d), UpdateMode::Continuous, "a job is running");
    d.state().model.cancel_job(sim_app::model::JobRef::Tuning);
    d.wait_result("the job gone", |d| !d.state().model.working());
    d.frames(AWAKE_FRAMES as usize + 5);
    assert!(idle(mode(&d)), "paused again, no job: {:?}", mode(&d));
    // Running again: continuous, with no input after the click either.
    d.button_of("ui-resume");
    d.wait("running", |d| !d.state().model.paused);
    d.frames(AWAKE_FRAMES as usize + 5);
    assert_eq!(mode(&d), UpdateMode::Continuous, "running and untouched");
}

/// The obstacle editor under Parameters: a box added there is in the config and, once the simulation has taken the
/// config, in the scene with its clearance; an edge edited to 0 is kept at the least the config takes (`MIN_OBSTACLE_M`,
/// it refuses 0); Remove takes the box out and undo brings it back, and once more takes the first edit back.
#[test]
fn an_obstacle_added_in_the_parameter_panel_reaches_the_config_and_the_scene_and_undo_brings_it_back() {
    let mut d = Driver::new();
    d.tab("ui-parameters");
    assert!(d.state().model.obstacle_list().is_empty());
    let header = format!("{} (0)", d.tr("ui-obstacles"));
    d.click(Role::Button, &header);
    d.settle();
    d.button_of("ui-obstacle-add");
    d.wait("the box in the config", |d| d.state().model.obstacle_list().len() == 1);
    d.wait("the box in the scene", |d| {
        d.state().model.scene.obstacles.len() == 1 && d.state().model.scene.clearance.is_some()
    });
    let added = d.state().model.obstacle_list();
    assert_eq!(added[0].name, "obstacle-1");
    assert_eq!(added[0].size, [0.1; 3]);
    // An edge of 0: kept at the least size, the other two as they were.
    let mut flat = added.clone();
    flat[0].size[0] = 0.0;
    d.state_mut().model.set_obstacles(&flat);
    d.wait("the edge kept above 0", |d| {
        d.state().model.obstacle_list().first().is_some_and(|o| o.size == [sim_app::model::MIN_OBSTACLE_M, 0.1, 0.1])
    });
    d.settle();
    d.button_of("ui-obstacle-remove");
    d.wait("the box removed", |d| d.state().model.obstacle_list().is_empty());
    // Each undo takes one step back: the removal, the edge, the box.
    d.state_mut().model.undo();
    d.wait("the box back", |d| d.state().model.obstacle_list().len() == 1);
    d.state_mut().model.undo();
    d.wait("the edge back", |d| d.state().model.obstacle_list().first().is_some_and(|o| o.size == [0.1; 3]));
    d.state_mut().model.undo();
    d.wait("the box gone", |d| d.state().model.obstacle_list().is_empty());
}

/// An obstacle put on a belt in the panel becomes boxes that ride through the view and that the cycle may wait for; as
/// one that goes from place to place it gets two of them, and closed for a repeat a third, back where it began. A motion
/// the panel does not write is kept when the name is edited.
#[test]
fn an_obstacle_is_given_a_motion_in_the_panel() {
    let mut d = Driver::new();
    d.tab("ui-parameters");
    let header = format!("{} (0)", d.tr("ui-obstacles"));
    d.click(Role::Button, &header);
    d.settle();
    d.button_of("ui-obstacle-add");
    d.wait("the box in the config", |d| d.state().model.obstacle_list().len() == 1);
    let motion = |d: &Driver| d.state().model.obstacle_list()[0].rest.get("motion").cloned();
    d.button_of("ui-obstacle-belt");
    d.wait("a belt", |d| motion(d).is_some_and(|m| m.get("pitch_m").is_some()));
    d.wait("its boxes in the view", |d| d.state().model.scene.obstacles.len() > 1);
    d.button_of("ui-obstacle-goes");
    d.wait("two places", |d| motion(d).and_then(|m| Some(m.get("at_s")?.as_array()?.len())) == Some(2));
    let repeat = d.tr("ui-obstacle-repeat").to_string();
    d.click(Role::CheckBox, &repeat);
    d.wait("closed", |d| motion(d).and_then(|m| Some(m.get("at_s")?.as_array()?.len())) == Some(3));
    let wait = d.tr("ui-obstacle-wait").to_string();
    d.click(Role::CheckBox, &wait);
    d.wait("waited for", |d| d.state().model.obstacle_list()[0].rest.get("wait").is_some());
    let mut renamed = d.state().model.obstacle_list();
    renamed[0].name = "cart".into();
    let was = renamed[0].rest.clone();
    d.state_mut().model.set_obstacles(&renamed);
    d.wait("renamed", |d| d.state().model.obstacle_list()[0].name == "cart");
    assert_eq!(d.state().model.obstacle_list()[0].rest, was);
    d.button_of("ui-obstacle-stands");
    d.wait("standing", |d| d.state().model.obstacle_list()[0].rest.is_empty());
}

/// "Diagnose" in the fault panel runs the cycle with and without the fault and shows what tells it: a dent in the middle of the travel at
/// a stretch that holds the middle.
#[test]
fn the_fault_panel_diagnoses_a_dent_to_its_place() {
    let mut d = Driver::new();
    d.tab("ui-parameters");
    d.state_mut().model.add_fault("guide", "dent");
    d.wait("the fault in the config", |d| d.state().model.fault_list().len() == 1);
    let header = format!("{} (1)", d.tr("ui-faults"));
    d.click(Role::Button, &header);
    d.settle();
    d.button_of("ui-fault-diagnose");
    d.wait_result("the diagnosis", |d| d.state().model.insight.diagnosis.is_some());
    d.settle();
    let model = &d.state().model;
    let found = &model.insight.diagnosis.as_ref().unwrap().1;
    // (`guide` without an axis dents every guide: the stretch found has to be the dent of the axis it names.)
    let sim_components::diagnose::Place::Along { axis: found_axis, from, to, .. } = found.place else {
        panic!("{found:?}")
    };
    let dented = found.expected.iter().any(|e| {
        matches!(e, sim_components::diagnose::Expected::Along { axis, at } if *axis == found_axis && (from..=to).contains(at))
    });
    assert!(dented, "{found:?}");
    let lines = found.lines(&model.tr);
    let shown = d.widgets();
    for line in &lines {
        assert!(shown.iter().any(|w| w.label == *line || w.value == *line), "{line} is not shown");
    }
}

/// The fault panel under Parameters: a fault added there is in the config's `fault`, its severity and start edited as one step, an
/// entry the machine refuses is said and leaves the config as it was, Remove takes it out, and each undo takes one step back.
#[test]
fn a_fault_added_in_the_parameter_panel_reaches_the_config_and_undo_brings_it_back() {
    let mut d = Driver::new();
    d.tab("ui-parameters");
    assert!(d.state().model.fault_list().is_empty());
    let choices = d.state().model.fault_choices();
    let (part, kinds) =
        choices.iter().find(|(p, _)| p == "guide").expect("the default machine's guide takes faults").clone();
    let header = format!("{} (0)", d.tr("ui-faults"));
    d.click(Role::Button, &header);
    d.settle();
    d.state_mut().model.add_fault(&part, kinds[0]);
    d.wait("the fault in the config", |d| d.state().model.fault_list().len() == 1);
    let mut edited = d.state().model.fault_list();
    assert_eq!((edited[0].part.as_str(), edited[0].severity, edited[0].start_s), (part.as_str(), 1.0, 0.0));
    edited[0].severity = 0.4;
    edited[0].start_s = 0.25;
    d.state_mut().model.set_faults(&edited);
    d.wait("the edit", |d| {
        d.state().model.fault_list().first().is_some_and(|f| f.severity == 0.4 && f.start_s == 0.25)
    });
    // A part the machine does not have is refused and the list stays.
    d.state_mut().model.add_fault("no-such-part", "wear");
    d.wait("the refusal", |d| d.state().model.fault_list().len() == 1 && !d.state().model.messages.is_empty());
    d.button_of("ui-fault-remove");
    d.wait("the fault removed", |d| d.state().model.fault_list().is_empty());
    d.state_mut().model.undo();
    d.wait("the fault back", |d| d.state().model.fault_list().len() == 1);
    d.state_mut().model.undo();
    d.wait("the edit taken back", |d| {
        d.state().model.fault_list().first().is_some_and(|f| f.severity == 1.0 && f.start_s == 0.0)
    });
    d.state_mut().model.undo();
    d.wait("the fault gone", |d| d.state().model.fault_list().is_empty());
    // What the panel does not show goes with its entry: with the first of two removed, the second keeps its own (no) pattern.
    d.state_mut().model.add_fault(&part, kinds[0]);
    d.state_mut().model.add_fault(&part, kinds[0]);
    let mut two = d.state_mut().model.fault_list();
    two[0].rest.insert("pattern".into(), toml::Value::String("intermittent".into()));
    two[0].rest.insert("period_s".into(), toml::Value::Float(0.5));
    two[0].rest.insert("duty".into(), toml::Value::Float(0.5));
    d.state_mut().model.set_faults(&two);
    d.state_mut().model.remove_fault(0);
    d.wait("one left", |d| d.state().model.fault_list().len() == 1);
    assert!(d.state().model.fault_list()[0].rest.is_empty(), "{:?}", d.state().model.fault_list());
    // One a running simulation was given looks otherwise like a configured one of its part and kind: it is marked.
    let mut one = d.state().model.fault_list();
    one[0].rest.insert("injected".into(), toml::Value::Boolean(true));
    d.state_mut().model.set_faults(&one);
    let shown = d.tr("ui-fault-injected");
    d.find_where(&format!("{shown} shown"), |w| w.role == Role::Label && w.value == shown);
}

/// With the path switch on, a click in the view adds one target to the cycle, at the pose the click looked at; a drag
/// only turns the camera; undo takes the target back; and with the switch off a click picks as before. The click goes
/// where the machine's own mapping puts a pose (0.5, 0.2) of the default machine, so the pose is known: it comes back.
#[test]
fn a_click_in_the_view_adds_a_target_where_it_looked_and_a_drag_adds_none() {
    let mut d = Driver::new();
    d.tab("ui-parameters");
    let before = d.state().model.waypoints();
    assert!(before.len() > 1 && d.state().model.can_place());
    let header = format!("{} ({})", d.tr("ui-path-targets"), before.len());
    d.click(Role::Button, &header);
    d.settle();
    let label = d.tr("ui-path-place");
    d.click(Role::CheckBox, &label);
    d.wait("the switch on", |d| d.state().panels.place);
    let aim = [0.5, 0.2];
    let place = d.state().model.scene_place(&aim).expect("a scene point");
    let at = d.on_screen(to_bevy(place));
    // A drag from there turns the camera and adds nothing.
    d.drag(MouseButton::Left, at, Vec2::new(30.0, 0.0), 4);
    d.frames(3);
    assert_eq!(d.state().model.waypoints().len(), before.len());
    let at = d.on_screen(to_bevy(place));
    d.click_at(at);
    d.wait("a target added", |d| d.state().model.waypoints().len() == before.len() + 1);
    let added = d.state().model.waypoints().pop().unwrap();
    assert!((added[0] - aim[0]).abs() < 1e-3 && (added[1] - aim[1]).abs() < 1e-3, "{added:?}");
    assert_eq!(d.state().panels.part, None, "no part picked");
    d.state_mut().model.undo();
    d.wait("the target gone", |d| d.state().model.waypoints().len() == before.len());
}

/// "Find a way round" looks for the ways in the background and only draws them; the config keeps its cycle until "Use
/// this way", which writes them in as one undo step that takes them out again; any other edit drops what was found. A
/// box across the straight traverse of the default gantry (the cycle of the router's own test) needs both moves routed.
#[test]
fn a_way_round_a_box_is_drawn_first_and_only_then_taken_and_undo_takes_it_out() {
    let mut d = Driver::new();
    d.tab("ui-parameters");
    for setting in [
        "profile.min_clearance_m = 0.04",
        "start.pose = [0.1, 0.05]",
        r#"obstacles = [{ name = "box", centre_m = [0.65, -0.05, -0.65], size_m = [0.1, 0.2, 0.2] }]"#,
        "cycle.segment = [{ target = [0.9, 0.05], dwell_s = 0.1, payload = true }, \
         { target = [0.1, 0.05], dwell_s = 0.1, payload = false }]",
    ] {
        d.state_mut().model.set_value(setting);
    }
    d.wait("the cycle set", |d| d.state().model.waypoints().len() == 2);
    let header = format!("{} (2)", d.tr("ui-path-targets"));
    d.click(Role::Button, &header);
    d.settle();
    d.button_of("ui-route-find");
    d.wait_result("a way found", |d| d.state().model.route.is_some());
    let moved = d.state().model.route.as_ref().unwrap().moved.clone();
    assert_eq!(moved, [0, 1]);
    assert!(d.state().model.route.as_ref().unwrap().lines.iter().all(|l| l.len() > 24));
    let has_via =
        |d: &Driver| d.state().model.config.array("cycle.segment").unwrap().iter().any(|s| s.get("via").is_some());
    assert!(!has_via(&d), "nothing taken yet");
    d.settle();
    d.button_of("ui-route-apply");
    d.wait("the way taken", |d| has_via(d));
    assert!(d.state().model.route.is_none());
    d.state_mut().model.undo();
    d.wait("the way out again", |d| !has_via(d));
    // Found again, then any edit drops it.
    d.settle();
    d.button_of("ui-route-find");
    d.wait_result("a way found again", |d| d.state().model.route.is_some());
    d.state_mut().model.set_value("profile.min_clearance_m = 0.03");
    d.wait("the way dropped", |d| d.state().model.route.is_none());
}

/// A target of the cycle is taken by its sphere in the view and dragged: it follows the pointer, the camera does not
/// turn, and the whole drag is one undo step. "After" on a target makes the next click add after that one, not at the
/// end.
#[test]
fn a_target_is_dragged_by_its_sphere_and_a_click_adds_after_the_one_asked_for() {
    let mut d = Driver::new();
    d.tab("ui-parameters");
    let before = d.state().model.waypoints();
    let header = format!("{} ({})", d.tr("ui-path-targets"), before.len());
    d.click(Role::Button, &header);
    d.settle();
    let label = d.tr("ui-path-place");
    d.click(Role::CheckBox, &label);
    d.wait("the switch on", |d| d.state().panels.place);
    let screen = |d: &mut Driver, pose: &[f64]| {
        let place = d.state().model.scene_place(pose).expect("a scene point");
        d.on_screen(to_bevy(place))
    };
    let at = screen(&mut d, &before[0]);
    let yaw = d.state().orbit.yaw;
    d.drag(MouseButton::Left, at, Vec2::new(40.0, 0.0), 6);
    d.wait("the target moved", |d| d.state().model.waypoints()[0] != before[0]);
    assert_eq!(d.state().orbit.yaw, yaw, "the camera stayed");
    assert_eq!(d.state().model.waypoints().len(), before.len());
    d.state_mut().model.undo();
    d.wait("the drag undone in one step", |d| d.state().model.waypoints() == before);
    // After the first target: the next click lands at index 1.
    d.state_mut().panels.place_after = Some(0);
    let aim = [0.5, 0.2];
    let at = screen(&mut d, &aim);
    d.click_at(at);
    d.wait("a target inserted", |d| d.state().model.waypoints().len() == before.len() + 1);
    let now = d.state().model.waypoints();
    assert!((now[1][0] - aim[0]).abs() < 1e-3 && (now[1][1] - aim[1]).abs() < 1e-3, "{now:?}");
    assert_eq!(now[0], before[0]);
    assert_eq!(now[2], before[1]);
}

/// The cycle's bars over the replay bar: a click opens a segment, whose button doubles it and whose box switches the
/// payload; a drag of a bar puts the segment in another place; each is one undo step. Run, the bars take the measured
/// times: a pass of the default machine takes what the plan of its axis limits says, to a profile cycle or two of each
/// segment (`CyclePlan` is worked out apart from the controller that runs it).
#[test]
fn the_cycle_is_edited_by_its_bars_and_they_take_the_time_it_took() {
    let mut d = Driver::new();
    let segments = |d: &Driver| d.state().model.config.array("cycle.segment").unwrap().clone();
    let before = segments(&d);
    assert!(before.len() > 2);
    let bar = |d: &mut Driver, i: usize| {
        let name = d.state().model.tr.tr_arg("ui-cycle-segment", &i.to_string());
        d.find(Role::Button, &name).rect.center()
    };
    let at = bar(&mut d, 2);
    d.click_at(Vec2::new(at.x, at.y));
    d.wait("the second segment open", |d| d.state().panels.segment == Some(1));
    d.settle();
    d.button_of("ui-cycle-double");
    d.wait("doubled", |d| segments(d).len() == before.len() + 1);
    assert_eq!((&segments(&d)[1], &segments(&d)[2]), (&before[1], &before[1]));
    assert_eq!(d.state().panels.segment, Some(2), "the copy is open");
    d.state_mut().model.undo();
    d.wait("one again", |d| segments(d) == before);

    d.settle();
    let label = d.tr("ui-cycle-payload");
    d.click(Role::CheckBox, &label);
    let holds = |s: &toml::Value| s.get("payload").unwrap().as_bool().unwrap();
    d.wait("the payload switched", |d| holds(&segments(d)[2]) != holds(&before[2]));
    d.state_mut().model.undo();
    d.wait("and back", |d| segments(d) == before);

    d.settle();
    let (from, to) = (bar(&mut d, 1), bar(&mut d, 3));
    d.drag(MouseButton::Left, Vec2::new(from.x, from.y), Vec2::new(to.x - from.x, 0.0), 6);
    d.wait("the first segment third", |d| segments(d) != before);
    let moved = segments(&d);
    assert_eq!((&moved[0], &moved[1], &moved[2]), (&before[1], &before[2], &before[0]));
    assert_eq!(moved[3..], before[3..]);
    d.state_mut().model.undo();
    d.wait("in order again", |d| segments(d) == before);

    let (planned, measured) = d.state().model.segment_times().expect("the plan of a plain cycle");
    assert!(!measured);
    d.state_mut().model.command(Command::StartCycle);
    d.wait_result("two passes", |d| d.state().model.segment_times().is_some_and(|t| t.1));
    let (first, _) = d.state().model.segment_times().unwrap();
    // The first pass started elsewhere; the next one runs as planned.
    d.wait_result("the next pass", |d| d.state().model.segment_times().is_some_and(|t| t.0[0] != first[0]));
    let (took, _) = d.state().model.segment_times().unwrap();
    for (i, (took, planned)) in took.iter().zip(&planned).enumerate() {
        assert!((took - planned).abs() < 0.005, "segment {}: {took} s, planned {planned} s", i + 1);
    }
    assert!(d.state().model.segment_now().is_some_and(|(i, along)| i < before.len() && along >= 0.0));
}

/// The text field beside the words `label` (on its row, or the row under it), once the window shows both.
fn beside(d: &mut Driver, label: &str) -> egui::Rect {
    d.eventually(&format!("the field beside {label}"), |d| {
        // The dialog's, in the middle of the window: the setup panel has the same words for the config's parts.
        let setup = d.regions()[SETUP];
        let widgets: Vec<Widget> = d.widgets().into_iter().filter(|w| !setup.intersects(w.rect)).collect();
        let words = |w: &&Widget| (w.label == label || w.value == label) && w.role != Role::TextInput;
        let name = widgets.iter().find(words).ok_or("no words")?;
        let below = |w: &&Widget| w.rect.bottom() > name.rect.top() && w.rect.top() < name.rect.bottom() + 30.0;
        let distance = |w: &&Widget| (w.rect.center() - name.rect.center()).length();
        let fields = widgets.iter().filter(|w| w.role == Role::TextInput).filter(below);
        fields.min_by(|a, b| distance(a).total_cmp(&distance(b))).map(|w| w.rect).ok_or_else(|| "no field".to_string())
    })
}

/// Opens the "New machine" dialog and waits for the family's values, which are read in the background, in their place.
fn new_machine_dialog(d: &mut Driver) {
    d.button_of("ui-new-machine");
    d.wait("the family's values", |d| {
        d.state().model.inputs.new_machine.as_ref().is_some_and(|form| form.numbers().is_ok_and(|n| !n.is_empty()))
    });
    d.settle();
}

/// The "New machine" dialog filled as a user would: the stroke and payload typed, a motor named, Create; the machine
/// opens with those values and runs its cycle.
#[test]
fn the_new_machine_dialog_makes_a_machine_that_runs_its_cycle() {
    let mut d = Driver::new();
    d.tab("ui-config");
    new_machine_dialog(&mut d);
    let field = |d: &mut Driver, path: &str| {
        let family = &sim_app::model::FAMILIES[0];
        let label = d.state().model.new_machine_label(family.fields().iter().find(|f| f.path == path).unwrap());
        beside(d, &label)
    };
    let stroke = field(&mut d, "geometry.stroke_m");
    d.type_into(stroke, "1.5");
    let payload = field(&mut d, "mass.payload_kg");
    d.type_into(payload, "3");
    // Out of its range the value is refused: Create stays off until it is right.
    let carriage = field(&mut d, "mass.carriage_kg");
    d.type_into(carriage, "-1");
    d.wait("the bad value seen", |d| d.state().model.inputs.new_machine.as_ref().is_some_and(|f| f.numbers().is_err()));
    d.type_into(carriage, "5");
    // An S210 motor with 400 V data (`motor_articles_for("400v")` also lists the 230 V-only ones, which are refused).
    let motor = "1FK2205-4AF";
    let label = d.tr("ui-parts-motor");
    let motor_field = beside(&mut d, &label);
    d.type_into(motor_field, motor);
    d.eventually("the dialog filled", |d| {
        let form = d.state().model.inputs.new_machine.clone();
        form.as_ref().filter(|f| f.numbers().is_ok() && f.parts[0] == motor).map(|_| ()).ok_or(format!("{form:?}"))
    });
    d.button_of("ui-new-create");
    d.eventually("the new machine", |d| {
        let m = &d.state().model;
        (m.entry.id == "new-axis").then_some(()).ok_or_else(|| format!("{:?}", m.messages))
    });
    assert!(d.state().model.inputs.new_machine.is_none(), "the dialog closes");
    let config = &d.state().model.config;
    assert_eq!(config.f64("geometry.stroke_m").unwrap(), 1.5);
    assert_eq!(config.f64("mass.payload_kg").unwrap(), 3.0);
    assert_eq!(config.get("parts.motor").unwrap().as_str(), Some(motor));
    d.tab("ui-motion");
    // The new machine's tool is drawn from its first frame, which may come a poll after the dialog closes (a Windows
    // runner read none on 14 December 2026).
    let tool = |d: &Driver| d.state().model.scene.tool;
    let still = d.eventually("the new machine's tool drawn", |d| tool(d).ok_or_else(|| "no tool yet".to_string()));
    d.button_of("ui-start-cycle");
    // The cycle's far target is 0.9 of the stroke: 1.35 m on the stroke of 1.5 m, beyond the template's 1 m.
    d.wait("the cycle reaches past the template's stroke", |d| tool(d).is_some_and(|t| (t[0] - still[0]).abs() > 1.0));
}

/// The window in the simple mode, switched to by its button in the bar, without the first-run hints.
fn simple_mode(lang: &'static str) -> Driver {
    let mut d = Driver::of(MACHINES[1], lang);
    d.button_of("simple-mode");
    d.wait("the simple mode", |d| d.state().panels.simple && d.state().model.simple.shown.is_some());
    d.settle();
    d
}

/// Scrolls the side panel the widget labelled by `key` is in until it stands in sight; where it is then.
fn in_sight(d: &mut Driver, role: Role, key: &str) -> egui::Rect {
    let label = d.tr(key);
    let mut before = egui::Rect::NOTHING;
    d.eventually(&format!("{label} in sight"), |d| {
        // The topmost, where a list has several.
        let named = d.widgets().into_iter().filter(|w| w.role == role && w.label == label);
        let found = named.min_by(|a, b| a.rect.top().total_cmp(&b.rect.top()));
        let Some(found) = found else { return Err("no such widget".into()) };
        let regions = d.regions();
        let panel = regions[if found.rect.left() < regions[SETUP].right() { SETUP } else { TOOLS }];
        let middle = panel.center();
        // Still, and not on its way there: a wheel's scroll runs on for some frames.
        let still = std::mem::replace(&mut before, found.rect) == found.rect;
        // The panel's own margin: the last widget of a tab scrolled to its end stands right above it.
        if panel.shrink2(egui::vec2(4.0, 8.0)).contains_rect(found.rect) {
            d.frames(2);
            return if still { Ok(found.rect) } else { Err("still scrolling".into()) };
        }
        d.move_to(Vec2::new(middle.x, middle.y));
        d.wheel(if found.rect.center().y > middle.y { -80.0 } else { 80.0 }, MouseScrollUnit::Pixel);
        d.frames(20);
        Err(format!("{:?} in {panel:?}", found.rect))
    })
}

/// Clicks the button labelled by `key` in a side panel, wherever it has to be scrolled to.
fn press(d: &mut Driver, key: &str) {
    let at = in_sight(d, Role::Button, key).center();
    d.click_at(Vec2::new(at.x, at.y));
}

/// Start, the traffic light and the way to the details and back: the same machine and config on both sides.
#[test]
fn the_simple_mode_judges_the_task_and_the_details_show_the_same() {
    use sim_app::model::Outcome;
    use sim_app::simple::Light;
    let mut d = simple_mode("en");
    for key in ["simple-step-machine", "simple-step-task", "simple-step-result"] {
        let label = d.tr(key);
        d.find_where(&label, |w| w.role == Role::Label && w.value == label);
    }
    assert!(!d.has(Role::Button, "Motion"), "the expert's tabs are gone");
    assert!(matches!(d.state().model.outcome(), Outcome::None));
    press(&mut d, "simple-start");
    d.wait_result("the result", |d| matches!(d.state().model.outcome(), Outcome::Done(_)));
    let Outcome::Done(found) = d.state().model.outcome() else { unreachable!() };
    assert_eq!((found.light, found.sentences), (Light::Green, vec![d.tr("simple-ok")]));
    let green = d.tr("simple-light-green");
    d.find_where("the green lamp in words", |w| w.label == green || w.value == green);
    // A slider moved takes the result away: it was of another setting.
    let weight = d.state().model.simple.shown.as_ref().unwrap().dials[0].clone();
    let slider = in_sight(&mut d, Role::Slider, "simple-slider-weight");
    d.click_at(Vec2::new(slider.right() - 2.0, slider.center().y));
    d.wait("the weight changed", |d| d.state().model.simple.shown.as_ref().unwrap().dials[0].value > weight.value);
    assert!(matches!(d.state().model.outcome(), Outcome::Changed));
    // To the details with everything as it is, and back, with a value the sliders cannot show named.
    let config = d.state().model.config.clone();
    press(&mut d, "simple-details");
    d.wait("the expert's panels", |d| !d.state().panels.simple);
    d.settle();
    let motion = d.tr("ui-motion");
    d.find(Role::Button, &motion);
    assert_eq!(d.state().model.config, config);
    d.state_mut().model.set_value("belt.damping_n_s_m = 1.0");
    d.button_of("simple-mode");
    d.wait("what is not shown", |d| d.state().model.simple.shown.as_ref().is_some_and(|s| s.hidden.len() == 1));
}

/// A part broken by one click is a fault of the config and turns the light red; the other click repairs it.
#[test]
fn a_part_breaks_and_is_repaired_by_a_click() {
    use sim_app::model::Outcome;
    use sim_app::simple::Light;
    let mut d = simple_mode("de");
    press(&mut d, "simple-break");
    d.wait("a fault in the config", |d| d.state().model.fault_list().len() == 1);
    press(&mut d, "simple-start");
    d.wait_result("the result", |d| matches!(d.state().model.outcome(), Outcome::Done(_)));
    let Outcome::Done(found) = d.state().model.outcome() else { unreachable!() };
    assert_eq!(found.light, Light::Red);
    assert_eq!(found.sentences.last(), Some(&d.tr("simple-advice-repair")));
    press(&mut d, "simple-fix");
    d.wait_result("a setting that works, started", |d| {
        d.state().model.simple.fixed.is_some() && matches!(d.state().model.outcome(), Outcome::Done(_))
    });
    let Outcome::Done(found) = d.state().model.outcome() else { unreachable!() };
    assert_eq!((found.light, d.state().model.fault_list().len()), (Light::Green, 0));
    press(&mut d, "simple-fix-undo");
    // The own setting back, and started again with it: the light is red as before.
    d.wait_result("the fault back", |d| {
        let red = matches!(d.state().model.outcome(), Outcome::Done(found) if found.light == Light::Red);
        d.state().model.fault_list().len() == 1 && d.state().model.simple.fixed.is_none() && red
    });
    press(&mut d, "simple-repair");
    d.wait("repaired", |d| d.state().model.fault_list().is_empty());
}

/// The crane starts the simple mode with its sway control on, with nothing said to be hidden or unsaved; one undo has the
/// shipped config back, which the expert's panels go by.
#[test]
fn the_simple_mode_starts_a_machine_as_its_file_says() {
    let crane = *MACHINES.iter().find(|m| m.simple.contains("input_shaping")).unwrap();
    let mut d = Driver::of(crane, "de");
    let shaped = |d: &Driver| d.state().model.config.bool("effects.input_shaping").unwrap();
    assert!(!shaped(&d));
    d.button_of("simple-mode");
    d.wait("the simple mode", |d| d.state().model.simple.shown.is_some());
    assert!(shaped(&d) && !d.state().model.dirty());
    assert_eq!(d.state().model.simple.shown.as_ref().unwrap().hidden, Vec::<String>::new());
    d.state_mut().model.undo();
    assert_eq!(d.state().model.config, crane.config());
}

/// A cancelled judgement, a fault only the expert's panels show and a setting changed under a result: none is green.
#[test]
fn no_stale_or_half_result_is_green() {
    use sim_app::model::Outcome;
    use sim_app::simple::Light;
    let mut d = simple_mode("en");
    d.state_mut().model.start_simple();
    assert!(matches!(d.state().model.outcome(), Outcome::Running));
    d.state_mut().model.cancel_job(sim_app::model::JobRef::Analysis(Analysis::Cycle));
    d.wait("the end of the cancelled run", |d| !matches!(d.state().model.outcome(), Outcome::Running));
    assert!(matches!(d.state().model.outcome(), Outcome::Failed));
    let half = d.state().model.config.to_text().unwrap()
        + "\n[[fault]]\npart = \"friction\"\nkind = \"lubrication_loss\"\nseverity = 0.05\n";
    let half = sim_core::Config::parse(&half).unwrap();
    *d.state_mut().model.config = half;
    d.frames(3);
    assert!(matches!(d.state().model.outcome(), Outcome::Changed));
    d.state_mut().model.start_simple();
    d.wait_result("the result", |d| matches!(d.state().model.outcome(), Outcome::Done(_)));
    let Outcome::Done(found) = d.state().model.outcome() else { unreachable!() };
    assert_eq!(found.light, Light::Amber, "{:?}", found.sentences);
    assert_eq!(found.sentences[0], d.tr("simple-broken-elsewhere"));
    assert!(found.figures.is_none());
    // The part on the floor: the slide without it passes every check, and does not do its task.
    let own = d.state().model.entry.config();
    *d.state_mut().model.config = own;
    d.frames(3);
    let offer = sim_app::simple::Offer::of(d.state().model.entry);
    let drop = offer.faults.iter().position(|(_, kind)| kind == "drop").unwrap();
    d.state_mut().model.set_broken(drop, true);
    d.frames(3);
    d.state_mut().model.start_simple();
    d.wait_result("the result", |d| matches!(d.state().model.outcome(), Outcome::Done(_)));
    let Outcome::Done(found) = d.state().model.outcome() else { unreachable!() };
    assert_eq!((found.light, found.technical.len()), (Light::Red, 0), "{:?}", found.sentences);
}

/// Without a mouse: Tab reaches a slider and "Start", both in sight; an arrow moves the one, Enter presses the other.
#[test]
fn the_simple_mode_goes_by_keyboard_alone() {
    use sim_app::model::Outcome;
    let mut d = simple_mode("de");
    d.resize(1280.0, 720.0);
    d.settle();
    let tab_to = |d: &mut Driver, role: Role, key: &str| {
        let label = d.tr(key);
        let focus = |d: &mut Driver| {
            d.app.world_mut().query::<&mut EguiContext>().iter_mut(d.app.world_mut()).find_map(|mut c| {
                let ctx = c.get_mut();
                let id = ctx.memory(|m| m.focused())?;
                ctx.read_response(id).map(|r| r.rect)
            })
        };
        for _ in 0..80 {
            d.key(KeyCode::Tab, Key::Tab);
            let Some(at) = focus(d) else { continue };
            if d.widgets().iter().any(|w| w.role == role && w.label == label && w.rect.intersects(at)) {
                // The panel scrolls there in some frames.
                d.frames(40);
                let (at, panel) = (focus(d).unwrap(), d.regions()[TOOLS]);
                assert!(panel.expand(1.0).contains_rect(at), "{label} has the focus out of sight: {at:?} of {panel:?}");
                return;
            }
        }
        panic!("Tab does not reach {label}");
    };
    let weight = |d: &Driver| d.state().model.simple.shown.as_ref().unwrap().dials[0].value;
    let before = weight(&d);
    tab_to(&mut d, Role::Slider, "simple-slider-weight");
    d.key(KeyCode::ArrowRight, Key::ArrowRight);
    d.wait("the weight changed", |d| weight(d) > before);
    tab_to(&mut d, Role::Button, "simple-start");
    d.enter();
    d.wait("the machine started", |d| !matches!(d.state().model.outcome(), Outcome::None | Outcome::Changed));
}

/// The four hints one after the other, and gone for good: the settings remember it, with the mode.
#[test]
fn the_first_hints_go_through_and_are_remembered() {
    let mut d = simple_mode("en");
    d.state_mut().panels.look.hint = Some(0);
    for i in 1..=4 {
        let title = d.tr(&format!("simple-hint-{i}-title"));
        d.find_where(&title, |w| w.role == Role::Label && w.value == title);
        assert_eq!(settings_of(d.state()).hints_seen, Some(false));
        d.button_of(if i < 4 { "simple-hint-next" } else { "simple-hint-done" });
        d.settle();
    }
    let stored = settings_of(d.state());
    assert_eq!((stored.simple, stored.hints_seen), (Some(true), Some(true)));
    d.button_of("simple-mode-expert");
    d.wait("the expert's panels", |d| !d.state().panels.simple);
    assert_eq!(settings_of(d.state()).simple, Some(false));
}

/// Another machine by its group and its card: no question about unsaved edits, as only the sliders were moved.
#[test]
fn a_card_picks_another_machine() {
    let mut d = simple_mode("en");
    d.state_mut().model.set_dial(0, 3.0);
    d.frames(3);
    let of = |m: &sim_core::MachineEntry| sim_app::simple::Offer::of(m).group;
    let here = d.state().model.entry;
    let other = *MACHINES.iter().find(|m| of(m) == of(here) && m.id != here.id).unwrap();
    press(&mut d, &format!("simple-use-{}", of(here)));
    press(&mut d, &format!("{}-simple", other.key));
    d.wait("the other machine", |d| d.state().model.entry.id == other.id && d.state().ask.is_none());
    d.wait("its sliders", |d| d.state().model.simple.shown.is_some() && d.state().panels.look.group.is_none());
}

/// Nothing sticks out of the simple mode's panel and nothing in it overlaps, in either language, at both sizes, with
/// the cards open, before and after a result.
#[test]
fn the_simple_panel_is_not_cut_off_in_either_language() {
    use sim_app::model::Outcome;
    let mut problems = Vec::new();
    for lang in LANGUAGES {
        let mut d = simple_mode(lang);
        press(&mut d, "simple-start");
        d.wait_result("the result", |d| matches!(d.state().model.outcome(), Outcome::Done(_)));
        for (width, height) in [(1920.0, 1080.0), (1280.0, 720.0)] {
            d.resize(width, height);
            for group in [None, Some(0), Some(4)] {
                d.state_mut().panels.look.group = group;
                d.settle();
                let panel = d.regions()[TOOLS];
                assert!(panel.width() < 0.35 * width, "the view stays large: {panel:?} of {width}");
                let inside: Vec<Widget> = d
                    .widgets()
                    .into_iter()
                    .filter(|w| w.rect.is_positive() && w.rect.center().x > panel.left() && w.rect.top() >= panel.top())
                    .filter(|w| {
                        !matches!(w.role, Role::TextRun | Role::GenericContainer | Role::Unknown | Role::ScrollBar)
                    })
                    .collect();
                assert!(inside.len() > 10);
                for (i, a) in inside.iter().enumerate() {
                    let name = |w: &Widget| format!("{:?} {:?}{:?} {:?}", w.role, w.label, w.value, w.rect);
                    if a.rect.left() < panel.left() || a.rect.right() > panel.right() {
                        problems.push(format!("{lang} {width} {group:?}: cut off: {}", name(a)));
                    }
                    for b in &inside[i + 1..] {
                        let overlap = a.rect.intersect(b.rect);
                        let within = a.rect.contains_rect(b.rect) || b.rect.contains_rect(a.rect);
                        if overlap.width() > 1.0 && overlap.height() > 1.0 && !within {
                            problems.push(format!("{lang} {width} {group:?}: overlap: {} and {}", name(a), name(b)));
                        }
                    }
                }
            }
        }
    }
    assert!(problems.is_empty(), "{}", problems.join("\n"));
}

/// "Why?" from the design tab: the answer names the causes and the levers, and "Take over" makes the change in the
/// config, one step to undo.
#[test]
fn why_is_answered_and_a_change_taken_over() {
    let mut d = Driver::new();
    d.tab("ui-design");
    let run = d.tr("ui-view-run");
    let first = d.in_region(TOOLS, Role::Button).into_iter().find(|w| w.label == run).expect("why's button");
    d.click_at(Vec2::new(first.rect.center().x, first.rect.center().y));
    d.wait_result("the answer", |d| d.state().model.views.why.is_some());
    let before = d.state().model.config.clone();
    d.settle();
    let take = d.tr("ui-take-over");
    let button = d.in_region(TOOLS, Role::Button).into_iter().find(|w| w.label == take).expect("a change to take over");
    d.click_at(Vec2::new(button.rect.center().x, button.rect.center().y));
    d.wait("the change made", |d| d.state().model.config != before);
    // Found for the config as it was: a second one is refused until it is asked again.
    let changed = d.state().model.config.clone();
    d.state_mut().model.take_over(TakeOver::Lever(1));
    assert!(d.state().model.config == changed && d.messages().contains(&"ui-analysis-stale"));
    d.state_mut().model.undo();
    assert!(d.state().model.config == before);
}

/// A task in the simple mode: the form behind "I have a task", the search, and a proposal opened as the machine shown;
/// a search stopped keeps the best of what it had.
#[test]
fn a_task_gives_a_machine_to_open() {
    use sim_app::search_views::ViewJob;
    let mut d = Driver::new();
    d.state_mut().panels.simple = true;
    d.frames(3);
    d.settle();
    d.button_of("simple-task-title");
    d.settle();
    d.state_mut().model.inputs.task.machines = vec![MACHINES[1].id];
    d.state_mut().model.inputs.task.payload_kg = 5.0;
    d.state_mut().model.inputs.task.per_min = 40.0;
    // The single belt axis: along x.
    d.state_mut().model.inputs.task.lift_m = 0.0;
    d.button_of("ui-design-run");
    d.wait("the search", |d| d.state().model.views.running(ViewJob::Design));
    d.wait_result("something simulated", |d| d.state().model.views.seen.lock().unwrap().len() > 3);
    d.state().model.cancel_job(JobRef::View(ViewJob::Design));
    d.wait("the best of what was simulated", |d| d.state().model.views.design.is_some());
    assert!(!d.state().model.views.design.as_ref().unwrap().found.all.is_empty());
    d.button_of("ui-design-run");
    // The first that does the task is shown while the search goes on.
    d.wait_result("a result on the way", |d| d.state().model.views.design_so_far);
    assert!(d.state().model.views.design.as_ref().unwrap().found.proposals.is_some());
    let so_far = d.tr("ui-design-so-far");
    d.find_where("that it is one", |w| w.value == so_far);
    d.wait_result("the proposals", |d| {
        !d.state().model.views.running(ViewJob::Design)
            && d.state().model.views.design.as_ref().is_some_and(|x| x.found.sets > 0)
    });
    let found = &d.state().model.views.design.as_ref().unwrap().found;
    let [cheapest, ..] = found.proposals.expect("an axis does 40 parts of 5 kg a minute");
    let config = found.all[cheapest].config.clone();
    let open = d.tr("ui-design-open");
    assert!(d.has(Role::Button, &open));
    open_proposal(&mut d.state_mut(), TakeOver::Proposal(cheapest));
    assert_eq!(d.state().model.entry.id, MACHINES[1].id);
    assert!(d.state().model.config == config && d.state().model.views.design.is_some());
    d.frames(5);
}

/// The design tab's stand: a table put under the machine is in the config and in the scene, its profiles are found, and
/// one taken over replaces it; undone, the machine stands as before.
#[test]
fn a_machine_is_put_on_a_table_and_its_profile_chosen() {
    use sim_app::search_views::ViewJob;
    let mut d = Driver::new();
    d.tab("ui-design");
    let before = d.state().model.config.clone();
    press(&mut d, "ui-stand-put");
    d.wait("the stand", |d| sim_components::stand::given(&d.state().model.config));
    let members = |d: &Driver| {
        let mut scene = sim_core::Scene::default();
        d.state().model.with_machine(|m| {
            let (mut s, mut t) = (Vec::new(), vec![0.0; m.motors().len()]);
            m.equilibrium(&d.state().model.config.f64s("start.pose").unwrap(), &mut s, &mut t);
            m.scene(&s, &mut scene);
        });
        scene.parts.iter().filter(|p| p.id == "stand-member").count()
    };
    // Sixteen members, each in two halves.
    assert_eq!(members(&d), 32);
    let model = &mut d.state_mut().model;
    model.views.start(ViewJob::StandProfiles, model.entry, &model.config, &model.inputs);
    d.wait_result("the profiles", |d| d.state().model.views.profiles.is_some());
    let (_, beam, found) = d.state().model.views.profiles.clone().unwrap();
    let i = found.iter().position(|c| c.ok).expect("some profile is stiff enough");
    assert!(!beam && found[i].hz.unwrap() >= 15.0 && found[..i].iter().all(|c| c.hz.unwrap() < 15.0));
    d.settle();
    d.state_mut().model.take_over(TakeOver::Profile(i));
    let member = &d.state().model.config.array("stand.member").unwrap()[0];
    assert_eq!(member.get("profile").and_then(|p| p.as_str()), Some(found[i].name.as_str()));
    d.state_mut().model.undo();
    d.state_mut().model.undo();
    assert!(d.state().model.config == before);
}

/// The schematic as a user would use it: opened on a new belt axis, an upright screw axis put on the carriage, the new
/// machine there with two motors; a box picked shows its values, one typed goes to the machine; taken back it is gone.
#[test]
fn an_axis_is_put_on_in_the_schematic() {
    let mut d = Driver::new();
    d.tab("ui-config");
    new_machine_dialog(&mut d);
    d.button_of("ui-new-create");
    d.wait("the belt axis", |d| d.state().model.entry.id == "new-axis");
    d.tab("ui-config");
    d.button_of("schematic-open");
    d.wait("the schematic", |d| d.state().model.drawing.is_some());
    let motors = |d: &Driver| d.state().model.session.motors.len();
    assert_eq!(motors(&d), 1);
    d.settle();
    d.button_of("schematic-add-axis");
    d.settle();
    let upright = d.tr("schematic-upright");
    let screw = d.tr("schematic-axis-screw");
    let row = d.find_where("the screw axis's row", |w| w.label == screw || w.value == screw).rect;
    let button = d.find_where("its upright button", |w| {
        w.role == Role::Button && w.label == upright && (w.rect.center().y - row.center().y).abs() < 8.0
    });
    d.click_at(Vec2::new(button.rect.center().x, button.rect.center().y));
    d.eventually("the axis put on", |d| {
        if motors(d) == 2 { Ok(()) } else { Err(format!("{:?}", d.state().model.messages)) }
    });
    let node = format!("carriage {}", d.tr("node-body"));
    d.settle();
    // A box is told in the canvas's own coordinates, before the zoom.
    let at = d.find(Role::Button, &node).rect.center();
    let at = d.app.world_mut().query::<&mut EguiContext>().iter_mut(d.app.world_mut()).find_map(|mut c| {
        let zoomed = c.get_mut().memory(|m| m.to_global.values().find(|t| t.scaling != 1.0).copied());
        zoomed.map(|t| t * at)
    });
    let at = at.expect("a zoomed canvas");
    d.click_at(Vec2::new(at.x, at.y));
    d.wait("the carriage picked", |d| {
        d.state().model.drawing.as_ref().is_some_and(|s| s.selected.as_deref() == Some("carriage"))
    });
    let mass = d.tr("param-mass_kg");
    d.settle();
    let nameless: Vec<_> = usability::controls(&mut d).into_iter().filter(|(_, name, _)| name.is_empty()).collect();
    assert!(nameless.is_empty(), "{nameless:#?}");
    let field = d.find_where("its mass", |w| w.role == Role::TextInput && w.label == mass).rect;
    d.type_into(field, "7.5");
    d.enter();
    d.eventually("the mass in the machine", |d| {
        let m = &d.state().model;
        let mass = m.config.f64("mass.carriage_kg").unwrap();
        if mass == 7.5 { Ok(()) } else { Err(format!("{mass} {field:?} {:?}", m.messages)) }
    });
    // The schematic's own, in the row of its other buttons: the setup panel has one of that name.
    let (undo, add) = (d.tr("schematic-undo"), d.tr("schematic-add-axis"));
    for _ in 0..2 {
        d.settle();
        let row = d.find(Role::Button, &add).rect.center().y;
        let at = d.find_where("the schematic's undo", |w| w.label == undo && (w.rect.center().y - row).abs() < 8.0);
        d.click_at(Vec2::new(at.rect.center().x, at.rect.center().y));
    }
    d.wait("the axis gone again", |d| motors(d) == 1);
}

/// Built on in the 3D view: the end of an axis pulled to a longer stroke, the camera staying; the carriage clicked is
/// what the next axis goes on.
#[test]
fn a_machine_is_built_on_in_the_view() {
    let mut d = Driver::new();
    let file = concat!(env!("CARGO_MANIFEST_DIR"), "/../../machines/xyz-portal.toml");
    d.state_mut().model.open_config(file);
    d.state_mut().model.paused = true;
    show_anew(&mut d.state_mut());
    d.settle();
    d.tab("ui-config");
    d.button_of("schematic-build");
    d.wait("building", |d| d.state().model.stroke_handles().len() == 3);
    d.settle();
    d.camera_still();
    let handle = d.state().model.stroke_handles()[0].clone();
    let from = d.on_screen(to_bevy(handle.to));
    let to = d.on_screen(to_bevy(handle.end(1.2 * handle.stroke)));
    let before = camera(&mut d);
    d.drag(MouseButton::Left, from, to - from, 8);
    d.eventually("the longer stroke", |d| {
        let m = &d.state().model;
        let now = m.stroke_handles().first().map_or(0.0, |h| h.stroke);
        if (now / handle.stroke - 1.2).abs() < 0.03 { Ok(()) } else { Err(format!("{now} {:?}", m.messages)) }
    });
    assert_eq!(before.rotation, camera(&mut d).rotation, "the view did not turn");
    let carriage = |d: &Driver| d.state().model.drawing.as_ref().and_then(|s| s.selected.clone());
    d.state_mut().model.draw(Draw::Select(Some("y_carriage".into())));
    d.settle();
    assert_eq!(carriage(&d).as_deref(), Some("y_carriage"));
    let said = d.state().model.tr.tr_arg("schematic-build-picked", "y_carriage");
    d.find_where("what is picked", |w| w.label == said || w.value == said);
}

/// What the tool can do, switched on in the view's controls: the body is there with its values and words, follows the
/// quantity picked, and goes when switched off.
#[test]
fn what_the_tool_can_do_is_drawn_and_told() {
    use sim_components::ability::Quantity;
    let mut d = Driver::new();
    d.button_of("ui-view-more");
    d.settle();
    for quantity in [Quantity::Velocity, Quantity::Stiffness] {
        let name = d.tr(quantity.key());
        d.click(Role::RadioButton, &name);
        d.eventually("the body picked", |d| {
            if d.state().overlays.ability == Some(quantity) { Ok(()) } else { Err("another".into()) }
        });
        d.settle();
        let body = d.state().model.ability(None, quantity).expect("the default machine has one");
        assert!(body.1.most > 0.0 && !body.1.faces.is_empty());
        let words = sim_components::ability::words(&d.state().model.tr, quantity, &body.1);
        for line in words {
            d.find_where("its words", |w| w.label == line || w.value == line);
        }
    }
    let off = d.tr("ui-view-ability-off");
    d.click(Role::RadioButton, &off);
    d.eventually("no body", |d| if d.state().overlays.ability.is_none() { Ok(()) } else { Err("still".into()) });
}

/// A lesson from the simple mode as a learner takes it: picked from the list, on to the step with something to do, that
/// solved by "Show me", ended; the machine from before is back, with its edit and what undoes it.
#[test]
fn a_lesson_is_taken_and_leaves_the_machine_as_it_was() {
    let mut d = Driver::new();
    d.button_of("simple-mode");
    d.settle();
    let (id, before) = (d.state().model.entry.id, d.state().model.config.clone());
    d.state_mut().model.set_param("effects.gravity", toml::Value::Boolean(false));
    let edited = d.state().model.config.clone();
    assert_ne!(before, edited);
    d.settle();
    d.button_of("lessons");
    d.settle();
    let title = format!("1. {}", d.tr("lesson-axis-and-motor"));
    d.click(Role::Button, &title);
    let step = |d: &Driver| d.state().model.course.as_ref().map(|c| c.step);
    d.wait("the first step", |d| step(d) == Some(0));
    d.wait("its torque", |d| d.state().model.course.as_ref().is_some_and(|c| c.measured[0].is_some()));
    assert_ne!(d.state().model.config, edited);
    assert!(d.state().model.lit("motor"));
    for i in 1..4 {
        d.settle();
        d.button_of("lesson-next");
        d.wait("the next step", |d| step(d) == Some(i));
    }
    d.settle();
    assert!(!d.state().model.course.as_ref().unwrap().done());
    d.button_of("lesson-show-me");
    d.wait("the goal met", |d| d.state().model.course.as_ref().is_some_and(|c| c.done()));
    d.settle();
    d.button_of("lesson-finish");
    d.wait("the end", |d| step(d).is_none());
    assert_eq!((d.state().model.entry.id, &*d.state().model.config), (id, &edited));
    d.state_mut().model.undo();
    assert_eq!(d.state().model.config, before);
}

/// A line file's numbers, and its full simulation as a recording that the 3D view plays in place of the machine: more
/// parts than the machine has, framed anew, back to the machine at the switch.
#[test]
fn a_line_is_worked_out_and_played_in_the_view() {
    let mut d = Driver::new();
    let folder = std::env::temp_dir().join(format!("sim-line-{}", std::process::id()));
    std::fs::create_dir_all(&folder).unwrap();
    let id = MACHINES[0].id;
    // Beside the line file: one from elsewhere is refused.
    std::fs::copy(format!("{}/../machine-{id}/conveyor.toml", env!("CARGO_MANIFEST_DIR")), folder.join("cell.toml"))
        .unwrap();
    let machine = |name: &str, at: f64| {
        format!(
            "[[machine]]\nname = \"{name}\"\nmachine = \"{id}\"\nconfig = \"cell.toml\"\nbelt = \"in\"\nat_m = {at}\n"
        )
    };
    let belt = "[[belt]]\nname = \"in\"\nlength_m = 4.0\nspeed_m_s = 0.2\nparts_per_min = 20.0\n";
    let file = folder.join("two.toml");
    let text = format!("time_s = 60.0\nrepeats = 2\n{belt}{}{}", machine("a", 0.8), machine("b", 2.5));
    std::fs::write(&file, text).unwrap();
    d.tab("ui-design");
    d.state_mut().model.inputs.line.file = file.display().to_string();
    d.state_mut().model.inputs.line.seconds = 1.0;
    d.settle();
    let alone = d.state().parts.len();
    press(&mut d, "ui-line-run");
    d.wait_result("the line's numbers", |d| d.state().model.views.line.is_some() || !d.messages().is_empty());
    assert!(d.state().model.views.line.is_some(), "{:?}", d.messages());
    press(&mut d, "ui-line-record");
    d.wait_result("the recording", |d| d.state().model.views.line_shown);
    d.wait("the line drawn", |d| d.state().line_drawn && d.state().parts.len() > alone);
    d.wait("it plays", |d| d.state().model.views.recorded.as_ref().is_some_and(|r| r.time > 0.1));
    let show = in_sight(&mut d, Role::CheckBox, "ui-line-show").center();
    d.click_at(Vec2::new(show.x, show.y));
    d.wait("the machine again", |d| !d.state().line_drawn && d.state().parts.len() == alone);
    std::fs::remove_dir_all(folder).unwrap();
}

/// The project tab: the machine shown goes into a folder as a variant, is checked beside the requirements, chosen, its offer
/// written; and a variant opens as the machine shown with the project still there.
#[test]
fn a_project_takes_the_machine_shown_and_writes_its_offer() {
    let mut d = Driver::new();
    let folder = std::env::temp_dir().join(format!("sim-project-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&folder);
    d.tab("ui-project-tab");
    d.state_mut().model.inputs.project.folder = folder.display().to_string();
    d.settle();
    press(&mut d, "ui-project-new");
    let file = folder.join("project.toml");
    let text = std::fs::read_to_string(&file).unwrap();
    std::fs::write(&file, text + "\n[[requirement]]\nname = \"Quick\"\nof = \"cycle_time_s\"\nmax = 1000.0\n").unwrap();
    d.state_mut().model.inputs.project.name = "First".into();
    d.settle();
    let shown = d.state().model.config.clone();
    press(&mut d, "ui-project-add");
    d.wait_result("the check", |d| d.state().model.views.project.is_some());
    {
        let state = d.state();
        let opened = state.model.views.project.as_ref().unwrap();
        assert!(opened.project.variants[0].config.same_as(&shown));
        assert_eq!(opened.checked[0].held[0].ok, Some(true));
    }
    d.state_mut().model.set_variant_status(0, "chosen");
    d.settle();
    {
        let state = d.state();
        let project = &state.model.views.project.as_ref().unwrap().project;
        assert!(project.variants[0].status == "chosen" && project.changes.last().unwrap().text.contains("First: "));
    }
    let step = folder.join("machine.step");
    d.state_mut().model.export_cad(&step.display().to_string());
    assert!(std::fs::read_to_string(&step).unwrap().contains("not a manufacturing drawing"));
    let model = folder.join("model.xml");
    d.state_mut().model.export_for(&model.display().to_string());
    assert!(std::fs::read_to_string(&model).unwrap().contains("<mujoco"));
    let linear = folder.join("model.m");
    d.state_mut().model.export_linear(&linear.display().to_string(), sim_components::linear::Friction::None);
    assert!(std::fs::read_to_string(&linear).unwrap().contains("sys = ss(A, B, C, D"));
    let offer = folder.join("offer.html");
    d.state_mut().model.write_offer(0, &offer.display().to_string());
    assert!(std::fs::read_to_string(offer).unwrap().contains("First"));
    let edited = d.state().model.config.clone();
    open_proposal(&mut d.state_mut(), TakeOver::Variant(0));
    d.frames(5);
    assert!(d.state().model.config.same_as(&edited) && d.state().model.views.project.is_some());
    std::fs::remove_dir_all(folder).unwrap();
}

/// The CAD tab from the file to the machine: the STEP file is shown in place of the machine, a click on its bore picks the
/// bore, that becomes a turning joint, the solid goes on it, and the machine made of it is shown with the link's own mesh in
/// place of the stick.
#[test]
fn a_step_file_becomes_a_machine() {
    let mut d = Driver::new();
    d.tab("ui-cad-tab");
    d.state_mut().model.inputs.cad_file =
        format!("{}/../sim-components/tests/step/block.step", env!("CARGO_MANIFEST_DIR"));
    d.settle();
    press(&mut d, "ui-cad-read");
    d.wait_result("the file", |d| d.state().model.views.cad.is_some() || !d.messages().is_empty());
    assert!(d.state().model.views.cad_shown, "{:?}", d.messages());
    d.eventually("the solid drawn", |d| {
        let world = d.app.world_mut();
        let drawn = world.query::<&cad_view::CadSolid>().iter(world).count();
        if drawn == 1 { Ok(()) } else { Err(format!("{drawn} solids")) }
    });
    d.frames(30);
    // The bore's wall, seen on the way down into it: where the window shows it, a click has to find it.
    let bore = {
        let state = d.state();
        let work = state.model.views.cad.as_ref().unwrap();
        let round =
            |f: &sim_components::step::Face| matches!(f.surface, sim_components::step::Surface::Cylinder { .. });
        let face = work.model.solids[0].faces.iter().position(round).unwrap();
        work.model.solids[0].faces[face].positions.iter().map(|p| p.map(f64::from)).collect::<Vec<_>>()
    };
    let is_round = |d: &Driver| {
        let state = d.state();
        state.model.views.cad.as_ref().unwrap().picked_joint().is_some_and(|j| !j.slides)
    };
    for p in bore {
        let at = d.on_screen(to_bevy(p));
        d.click_at(at);
        if is_round(&d) {
            break;
        }
    }
    assert!(is_round(&d), "no click on the bore's wall picked it");
    press(&mut d, "ui-cad-add-turn");
    d.settle();
    {
        let mut state = d.state_mut();
        let work = state.model.views.cad.as_ref().unwrap();
        assert!(work.plan.joints.len() == 1 && work.at == [0.0]);
        let mut plan = work.plan.clone();
        let steel = sim_machines::cad_machine::Weight::Density(7850.0);
        sim_app::cad::CadWork::assign(&mut plan, 0, &work.model.solids[0], Some((1, steel)));
        state.model.cad(CadAction::Plan(plan));
    }
    let folder = std::env::temp_dir().join(format!("sim-cad-{}", std::process::id()));
    std::fs::create_dir_all(&folder).unwrap();
    let file = folder.join("mine.toml").display().to_string();
    d.state_mut().model.build_cad(&file);
    d.eventually("the link's mesh in place of the stick", |d| {
        let world = d.app.world_mut();
        let drawn = world.query::<&cad_view::LinkMesh>().iter(world).count();
        if drawn == 1 && world.resource::<cad_view::Dressed>().0 { Ok(()) } else { Err(format!("{drawn} meshes")) }
    });
    d.frames(3);
    {
        let state = d.state();
        assert!(!state.model.views.cad_shown);
        let stick = state.part_ids.iter().position(|id| *id == "link").unwrap();
        let drawn = d.app.world().get::<Transform>(state.parts[stick].0).unwrap();
        assert_eq!(drawn.scale, Vec3::ZERO);
    }
    std::fs::remove_dir_all(folder).unwrap();
}

/// All loops together, the strength of the config's parts and the cycle with every physical effect, each at its button.
#[test]
fn the_commissioning_tab_judges_loops_strength_and_full_physics() {
    let mut d = Driver::new();
    let entry = MACHINES
        .iter()
        .find(|m| {
            let cfg = m.config();
            cfg.f64("mass.carriage_kg").is_ok() && cfg.f64s("start.pose").is_ok_and(|p| p.len() == 1)
        })
        .unwrap();
    switch_machine(&mut d.state_mut(), entry);
    d.tab("ui-practice");
    d.settle();
    // Nothing to judge: said, and no table.
    press(&mut d, "ui-practice-strength-run");
    d.wait_result("the refusal", |d| !d.messages().is_empty());
    assert!(d.state().model.views.studied(ViewJob::Strength).is_none());
    d.state_mut().model.messages.clear();
    for (button, job, quantity) in [
        ("ui-practice-mimo-run", ViewJob::CoupledMargins, "mimo_disk_margin"),
        ("ui-practice-full-run", ViewJob::FullPhysics, "full_effect_share"),
    ] {
        press(&mut d, button);
        d.wait_result(button, |d| d.state().model.views.studied(job).is_some());
        let state = d.state();
        let study = state.model.views.studied(job).unwrap();
        assert!(study.findings.rows.iter().any(|r| r.quantity == quantity), "{button}");
    }
    assert!(d.messages().is_empty(), "{:?}", d.messages());
}

/// The loops tuned at their button on a gain divided by four: the raised gain is shown and taken into the config. One motor,
/// one pose and no notch, which is the least work.
#[test]
fn the_commissioning_tab_tunes_the_loops() {
    const KP: &str = "drive.velocity_kp_nm_s_rad";
    let mut d = Driver::new();
    let one_motor = |m: &&&sim_core::MachineEntry| {
        let cfg = m.config();
        cfg.f64(KP).is_ok() && cfg.f64s("start.pose").is_ok_and(|p| p.len() == 1)
    };
    switch_machine(&mut d.state_mut(), MACHINES.iter().find(one_motor).unwrap());
    d.settle();
    d.tab("ui-practice");
    d.state_mut().model.set_param("cycle.segment", toml::Value::Array(Vec::new()));
    d.state_mut().model.inputs.practice.tune.notch = false;
    let start = d.state().model.config.f64(KP).unwrap() / 4.0;
    d.state_mut().model.set_param(KP, start.into());
    d.settle();
    press(&mut d, "ui-practice-tune-run");
    d.wait_result("the tuning", |d| d.state().model.views.studied(ViewJob::Tune).is_some() || !d.messages().is_empty());
    assert!(d.messages().is_empty(), "{:?}", d.messages());
    press(&mut d, "ui-practice-take");
    d.settle();
    let taken = d.state().model.config.f64(KP).unwrap();
    assert!(taken > 1.5 * start, "{taken} from {start}");
    let state = d.state();
    let found = &state.model.views.studied(ViewJob::Tune).unwrap().findings;
    assert!(found.rows.iter().any(|r| r.quantity == "tune_kp" && r.before == Some(start)), "{:?}", found.rows);
}

/// The drive settings with the drive's own parameters, under the parts list once it is opened and a family is chosen.
#[test]
fn the_drive_parameters_are_listed_for_the_family_chosen() {
    let mut d = Driver::new();
    d.tab("ui-config");
    d.settle();
    press(&mut d, "parameters-title");
    d.settle();
    d.state_mut().model.inputs.family = Some(sim_components::parameters::Family::S210);
    let rows = |d: &Driver| match d.state().model.drive_parameters() {
        Some(Ok(rows)) => rows.len(),
        Some(Err(e)) => panic!("{e:?}"),
        None => 0,
    };
    d.wait("the parameters", |d| rows(d) > 0);
    d.settle();
    let model = &d.state().model;
    let listed = sim_components::parameters::list(model.entry, &model.config, model.inputs.family).unwrap();
    let Some(Ok(shown)) = model.drive_parameters() else { panic!() };
    assert_eq!(shown.len(), listed.len());
    assert!(shown.iter().any(|r| r.parameter == "p1460"), "the velocity gain's parameter");
}

/// The FMU dialog from its button: what the FMU will hold is listed, FMI 3.0 chosen, and the files written hold the config as
/// it is, as an FMU and in a shell; a cancelled export leaves no file. In a build without the FMI library the dialog says so
/// and offers nothing.
#[test]
fn the_fmu_dialog_writes_what_it_shows() {
    use sim_app::model::Package;
    let mut d = Driver::new();
    d.tab("ui-config");
    d.settle();
    press(&mut d, "ui-fmu-export");
    d.wait("what the FMU will hold", |d| d.state().model.fmu_content().is_some());
    d.settle();
    if let Err(place) = sim_fmi::own_library() {
        assert_eq!(d.state().model.fmu_content(), Some(&Err(("ui-fmu-library", place))));
        return;
    }
    let inputs = match d.state().model.fmu_content() {
        Some(Ok(variables)) => variables.iter().filter(|v| v.causality() == "input").count(),
        other => panic!("{:?}", other.map(|c| c.is_ok())),
    };
    let head = d.state().model.tr.tr_arg("ui-fmu-inputs", &inputs.to_string());
    assert!(inputs > 0 && d.has(Role::Button, &head), "{head}");
    let fmi3 = d.tr("ui-fmu-fmi3");
    d.click(Role::RadioButton, &fmi3);
    d.settle();
    let form = d.state().model.inputs.fmu.clone().unwrap();
    assert!(form.fmi3);
    let folder = std::env::temp_dir().join(format!("sim-app-fmu-{}", std::process::id()));
    std::fs::create_dir_all(&folder).unwrap();
    let file = |name: &str| folder.join(name).display().to_string();
    // Stored without compression, so the descriptions read as they are.
    let holds = |name: &str, text: &str| {
        let bytes = std::fs::read(file(name)).unwrap();
        bytes.windows(text.len()).any(|at| at == text.as_bytes())
    };
    let shell = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/shell.toml").to_string();
    for (name, package) in [("axis.fmu", Package::Fmu), ("axis.aasx", Package::Shell)] {
        let form = sim_app::model::FmuForm { author: "An Author".into(), shell: shell.clone(), ..form.clone() };
        d.state_mut().model.inputs.fmu = Some(form);
        d.state_mut().model.export_fmu(&file(name), package);
        assert!(d.state().model.inputs.fmu.is_none(), "the dialog closes");
        d.wait_result(name, |d| !d.state().model.fmu_running());
        assert_eq!(d.messages(), ["ui-fmu-written"], "{:?}", d.state().model.messages);
        d.state_mut().model.messages.clear();
    }
    assert!(holds("axis.fmu", "fmiVersion=\"3.0\"") && holds("axis.fmu", "An Author"));
    assert!(holds("axis.fmu", &d.state().model.config.to_text().unwrap()), "the config as it is");
    assert!(holds("axis.aasx", ".fmu"));
    // Cancelled before it writes.
    d.state_mut().model.inputs.fmu = Some(form);
    d.on_window(|d| {
        let model = &mut d.state_mut().model;
        model.export_fmu(&folder.join("none.fmu").display().to_string(), Package::Fmu);
        model.cancel_job(JobRef::Fmu);
    });
    d.wait_result("the end of the export", |d| !d.state().model.fmu_running());
    assert_eq!(d.messages(), ["ui-job-cancelled"]);
    assert!(!folder.join("none.fmu").exists());
    std::fs::remove_dir_all(&folder).unwrap();
}

/// Opened while another machine is on its way, the dialog closes when that is there: it is about the machine left, and
/// nothing works out its content any more.
#[test]
fn the_fmu_dialog_closes_with_its_machine() {
    let mut d = Driver::new();
    d.on_window(|d| {
        switch_machine(&mut d.state_mut(), MACHINES[1]);
        d.state_mut().model.open_fmu();
    });
    assert!(d.state().model.inputs.fmu.is_some());
    d.wait("the other machine", |d| d.state().model.entry.id == MACHINES[1].id);
    assert!(d.state().model.inputs.fmu.is_none());
}

/// The commissioning tab: a setting goes into the config, the distance follows from it, and a recording of a machine with a
/// heavier carriage gives its mass, which is taken over. It is recorded at every step of the simulation, several to each
/// setpoint, as a drive may: without `one_per_setpoint` the match found nothing (4.00 kg, 1.9 rad of difference left).
#[test]
fn the_commissioning_tab_sizes_and_matches() {
    use toml::Value;
    let mut d = Driver::new();
    // One motor and a carriage to weigh; few uncertain values, so the worst stop is found soon.
    let entry = MACHINES
        .iter()
        .find(|m| {
            let cfg = m.config();
            cfg.f64("mass.carriage_kg").is_ok() && cfg.f64s("start.pose").is_ok_and(|p| p.len() == 1)
        })
        .unwrap();
    switch_machine(&mut d.state_mut(), entry);
    d.settle();
    d.tab("ui-practice");
    d.state_mut().model.set_param("safety.device", Value::String("scanner".into()));
    d.state_mut().model.set_param("safety.detection_capability_m", Value::Float(0.07));
    assert!(d.messages().is_empty(), "{:?}", d.messages());
    d.state_mut().model.inputs.practice.stops = 2;
    d.settle();
    press(&mut d, "ui-practice-safety-run");
    d.wait_result("the distance", |d| d.state().model.views.studied(ViewJob::Safety).is_some());
    let shown = |d: &Driver| {
        let state = d.state();
        let study = state.model.views.studied(ViewJob::Safety).unwrap();
        study.findings.rows.iter().any(|r| r.quantity == "safety_distance" && r.of == "scanner" && r.value > 0.85)
    };
    assert!(shown(&d));
    // The other studies of the tab from the top down (scrolled up, a button may stop behind the tabs), the stops with a
    // band of two runs.
    d.state_mut().model.inputs.practice.samples = 2;
    d.settle();
    for (key, kind, quantity) in [
        ("ui-practice-stop-run", ViewJob::Stop, "stopping_time"),
        ("ui-practice-performance-run", ViewJob::Performance, "performance_level"),
        ("ui-practice-contact-run", ViewJob::Contact, "contact_speed"),
        ("ui-practice-accuracy-run", ViewJob::Accuracy, "tool_accuracy"),
    ] {
        press(&mut d, key);
        d.wait_result(key, |d| d.state().model.views.studied(kind).is_some() || !d.messages().is_empty());
        assert!(d.messages().is_empty(), "{:?}", d.messages());
        let state = d.state();
        let rows = &state.model.views.studied(kind).unwrap().findings.rows;
        let row = rows.iter().find(|r| r.quantity == quantity).unwrap();
        assert_eq!(row.band.is_some(), kind != ViewJob::Performance, "{row:?}");
    }
    d.state_mut().model.inputs.practice.samples = 0;

    let folder = std::env::temp_dir().join(format!("sim-measure-{}", std::process::id()));
    std::fs::create_dir_all(&folder).unwrap();
    d.state_mut().model.write_runs(&folder.display().to_string());
    d.state_mut().model.messages.clear();
    // The machine "as built": a carriage of 5 kg where the config says 4.
    let mut built = entry.config();
    built.set("mass.carriage_kg", Value::Float(5.0)).unwrap();
    // Driven empty, as the instructions say.
    built.set("effects.payload", false.into()).unwrap();
    for run in sim_components::measure::plan(entry, &entry.config()).unwrap() {
        let mut sim = sim_components::Sim::new(entry, &built).unwrap();
        sim.command(Command::Trajectory(run.points.clone())).unwrap();
        let mut seen = sim_components::trace::Trace::default();
        let end = run.points.last().unwrap().0;
        while sim.time() < end {
            sim.step();
            seen.record(&sim);
        }
        let columns = ["angle_setpoint", "angle", "speed", "torque"].map(|c| format!("motor.m.{c}")).join(",");
        let mut text = format!("time[s],{columns}\n");
        let m = &seen.motors[0];
        for (i, t) in seen.time.iter().enumerate() {
            text += &format!("{t},{},{},{},{}\n", m.setpoint[i], m.angle[i], m.speed[i], m.torque[i]);
        }
        std::fs::write(folder.join(format!("{}.csv", run.name)), text).unwrap();
    }
    let file = |name: &str| folder.join(name).display().to_string();
    d.state_mut().model.inputs.practice.fit_file = file("fit.csv");
    d.state_mut().model.inputs.practice.check_files = file("check.csv");
    d.settle();
    press(&mut d, "ui-practice-measure-run");
    d.wait_result("the match", |d| {
        d.state().model.views.studied(ViewJob::Measure).is_some() || !d.messages().is_empty()
    });
    assert!(d.messages().is_empty(), "{:?}", d.messages());
    press(&mut d, "ui-practice-take");
    d.settle();
    let mass = d.state().model.config.f64("mass.carriage_kg").unwrap();
    assert!((mass - 5.0).abs() < 0.1, "{mass}");
    d.state_mut().model.write_study(ViewJob::Measure, &file("report.html"));
    assert!(std::fs::read_to_string(file("report.html")).unwrap().contains("mass.carriage_kg"));
    std::fs::remove_dir_all(folder).unwrap();

    press(&mut d, "ui-practice-tolerances-run");
    d.wait_result("the tolerances", |d| d.state().model.views.studied(ViewJob::Tolerances).is_some());
    let said = |d: &Driver| {
        let state = d.state();
        let found = &state.model.views.studied(ViewJob::Tolerances).unwrap().findings;
        found.get("tolerance_95", "workspace").is_some() && found.notes.iter().any(|n| n.0 == "tolerances-assumed")
    };
    assert!(said(&d));
}

/// Picked, another machine is built while the one shown runs on. What is started meanwhile would be gone with that one
/// and is refused aloud; what stops it still does, and the new machine takes the first start given to it.
#[test]
fn a_start_is_not_lost_while_another_machine_opens() {
    let mut d = Driver::new();
    d.on_window(|d| switch_machine(&mut d.state_mut(), MACHINES[1]));
    // No frame since: the machine cannot have come yet.
    let mut state = d.state_mut();
    assert!(state.model.machine_leaves());
    for (action, left) in [
        (ui::Action::Command(Command::StartCycle), true),
        (ui::Action::RunAnalysis(Analysis::Cycle), true),
        (ui::Action::StartSimple, true),
        (ui::Action::Command(Command::Stop), false),
        (ui::Action::Command(Command::Disable), false),
    ] {
        state.model.messages.clear();
        assert_eq!(left_behind(&mut state.model, &action), left);
        assert_eq!(state.model.messages.iter().any(|m| m.0 == "ui-opening-start"), left);
    }
    d.wait("the other machine", |d| d.state().model.entry.id == MACHINES[1].id);
    let start = ui::Action::Command(Command::StartCycle);
    assert!(!left_behind(&mut d.state_mut().model, &start));
    command(&mut d.state_mut(), Command::StartCycle);
    d.wait("its cycle", |d| d.state().model.segment_now().is_some());
}

/// Whatever the user does, no frame of the window waits for it: the machines heaviest for it (the first in the list, the
/// one with the most motors and the slowest to analyse), through what has held the window up before. The guard
/// (`Driver::update`) panics where a simulation is built, a cycle analysed or a map worked out on the window's thread; the
/// limit on the thread's work catches what no guard stands on, wide enough for a slow runner.
mod no_frame_waits {
    use super::*;

    fn through_everything(entry: &'static sim_core::MachineEntry) {
        let mut d = Driver::of(entry, "en");
        d.longest_ms = 0.0;
        // As the window's own code does it: what a click calls, called on the window's thread.
        fn act<T>(d: &mut Driver, act: impl FnOnce(&mut State) -> T) -> T {
            let done = d.on_window(|d| act(&mut d.state_mut()));
            d.frames(1);
            done
        }
        let there = |d: &mut Driver, what: &str| {
            d.wait_result(what, |d| d.state().model.catching_up().is_none() && d.state().ghost_job.is_none())
        };
        // The cycle at speed under the longest window of the scopes, its path and the ghost beside it.
        act(&mut d, |s| {
            s.model.command(Command::StartCycle);
            s.model.set_speed(8.0);
            s.model.window_s = 60.0;
            s.overlays = ui::Overlays { controls: true, frames: true, forces: true, load: true, ..s.overlays };
            let effect = format!("effects.{}", s.model.inputs.compare_effect);
            start_ghost(s, Other::Effect(effect));
        });
        d.frames(60);
        there(&mut d, "the compared run");
        assert!(d.state().ghost.is_some(), "{:?}", d.state().model.messages);
        // A target dragged, and then a fault's slider.
        let segments = d.state().model.config.array("cycle.segment").cloned().unwrap_or_default();
        for i in 0..20 {
            let mut segments = segments.clone();
            let target = segments.first_mut().and_then(|s| s.get_mut("target")).and_then(|t| t.as_array_mut());
            if let Some(toml::Value::Float(x)) = target.and_then(|t| t.first_mut()) {
                *x += 1e-5 * f64::from(i);
                act(&mut d, |s| s.model.write_segments(segments, Some("drag")));
            }
        }
        if let Some((part, kinds)) = d.state().model.fault_choices().into_iter().next() {
            act(&mut d, |s| s.model.add_fault(&part, kinds[0]));
            for i in 0..20 {
                let mut list = d.state().model.fault_list();
                list[0].severity = 0.01 + 1e-3 * f64::from(i);
                act(&mut d, |s| s.model.set_faults(&list));
            }
        }
        // The views worked out from the config: the workspace map, the friction and thermal views, the ability body.
        for tools in [ui::ToolTab::Path, ui::ToolTab::EffectViews, ui::ToolTab::Views, ui::ToolTab::Search] {
            act(&mut d, |s| s.panels.tools = tools);
            d.frames(3);
        }
        act(&mut d, |s| s.overlays.ability = Some(sim_components::ability::Quantity::ALL[0]));
        there(&mut d, "the views of the config");
        act(&mut d, |s| s.model.find_modes());
        act(&mut d, |s| s.model.keep_live());
        act(&mut d, keep_ghost);
        act(&mut d, |s| s.model.undo());
        act(&mut d, |s| s.model.run_analysis(Analysis::Search));
        d.frames(5);
        act(&mut d, |s| s.model.cancel_job(JobRef::Analysis(Analysis::Search)));
        // Another machine, and the simple mode with its sliders.
        let other = if entry.id == MACHINES[0].id { MACHINES[1] } else { MACHINES[0] };
        act(&mut d, |s| switch_machine(s, other));
        d.wait("the other machine", |d| d.state().model.entry.id == other.id && d.state().bounds.is_some());
        let panels = ui::PanelState { simple: true, ..d.state().panels };
        act(&mut d, |s| (s.panels = panels, s.model.show_simple(true)).1);
        d.wait("the sliders", |d| d.state().model.simple.shown.is_some());
        act(&mut d, |s| s.model.start_simple());
        d.wait("the start", |d| d.state().model.opening().is_none());
        d.frames(5);

        assert!(d.app.world().resource::<frames::FrameTimes>().table().is_some(), "no frame times recorded");
        println!("{}: {:.0} ms at most", entry.id, d.longest_ms);
        assert!(d.longest_ms < 400.0, "a frame's work or a click's took {:.0} ms", d.longest_ms);
    }

    #[test]
    fn of_the_first_machine() {
        through_everything(MACHINES[0]);
    }

    #[test]
    fn of_the_machine_with_the_most_motors() {
        let motors = |m: &sim_core::MachineEntry| (m.build)(&m.config()).map_or(0, |m| m.motors().len());
        through_everything(MACHINES.iter().max_by_key(|m| motors(m)).unwrap());
    }

    #[test]
    fn of_the_palletising_arm() {
        through_everything(sim_machines::find("palletiser").unwrap());
    }
}
