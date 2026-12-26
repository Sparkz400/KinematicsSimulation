//! Copying and pasting, numbers in the reader's language, where files go, drafts, shortcuts, the settings and what a
//! screen reader is told, in the window itself.

use super::*;
use sim_app::draft::Draft;
use std::collections::BTreeMap;

const SHIFT: (KeyCode, Key) = (KeyCode::ShiftLeft, Key::Shift);

impl Driver {
    /// `c` with `held` down.
    fn chord(&mut self, held: &[(KeyCode, Key)], code: KeyCode, c: &str) {
        for (code, key) in held {
            self.hold(*code, key.clone(), true);
        }
        self.key(code, Key::Character(c.into()));
        for (code, key) in held {
            self.hold(*code, key.clone(), false);
        }
    }

    /// Text as bevy_egui hands on what Ctrl+V finds in the clipboard.
    fn paste(&mut self, text: &str) {
        let context =
            self.app.world_mut().query_filtered::<Entity, With<EguiContext>>().single(self.app.world()).unwrap();
        self.send(bevy_egui::input::EguiInputEvent { context, event: egui::Event::Text(text.into()) });
        self.frames(1);
    }

    fn copied(&mut self) -> Vec<String> {
        std::mem::take(&mut self.app.world_mut().resource_mut::<Copied>().0)
    }

    fn folder(&self) -> std::path::PathBuf {
        self.state().desk.folder.clone().expect("a test has a folder of its own").into()
    }
}

/// Ctrl+C and Ctrl+X take a field's text, and what is pasted from a table's cell is the text without its line break.
#[test]
fn a_field_is_copied_cut_and_pasted() {
    let mut d = Driver::new();
    d.tab("ui-parameters");
    let field = d.first_in(SETUP, Role::TextInput).rect;
    d.type_into(field, "a word");
    d.chord(&[CTRL], KeyCode::KeyA, "a");
    d.chord(&[CTRL], KeyCode::KeyC, "c");
    assert_eq!(d.copied(), ["a word"]);
    assert_eq!(d.state().model.inputs.assignment, "a word");
    d.chord(&[CTRL], KeyCode::KeyX, "x");
    assert_eq!(d.copied(), ["a word"]);
    d.wait("the text cut", |d| d.state().model.inputs.assignment.is_empty());
    d.paste("mass = 1,5\r\n");
    d.wait("the cell pasted", |d| !d.state().model.inputs.assignment.is_empty());
    assert_eq!(d.state().model.inputs.assignment, "mass = 1,5");
}

/// Messages, a table and a plot's values are copied with tabs between them; the numbers with a comma where the settings
/// ask for it.
#[test]
fn messages_tables_and_plots_are_copied_with_tabs() {
    let mut d = Driver::new();
    d.state_mut().model.say(("ui-file-unreadable", "first".into()));
    d.state_mut().model.say(("ui-file-unreadable", "second".into()));
    d.button_of("ui-copy-messages");
    let said = d.state().model.tr.tr_arg("ui-file-unreadable", "first");
    let copied = d.copied().concat();
    assert!(copied.lines().count() == 2 && copied.starts_with(&said), "{copied}");

    d.tab("ui-analysis");
    d.on_window(|d| d.state_mut().model.run_analysis(Analysis::Cycle));
    d.wait_result("the cycle analysed", |d| d.state().model.cycle_report.is_some());
    d.settle();
    press(&mut d, "ui-copy-table");
    let copied = d.copied().concat();
    let rows: Vec<Vec<&str>> = copied.lines().map(|l| l.split('\t').collect()).collect();
    assert!(rows.len() > 1 && rows[0].len() > 1 && rows.iter().all(|r| r.len() == rows[0].len()), "{copied}");
    let decimal = |text: &str, mark: char| {
        let digit = |c: Option<char>| c.is_some_and(|c| c.is_ascii_digit());
        text.match_indices(mark)
            .any(|(i, _)| digit(text[..i].chars().next_back()) && digit(text[i + 1..].chars().next()))
    };
    assert!(decimal(&copied, '.') && !decimal(&copied, ','), "{copied}");
    d.state_mut().model.units.comma = true;
    press(&mut d, "ui-copy-table");
    let with = d.copied().concat();
    assert!(decimal(&with, ',') && !decimal(&with, '.') && with.lines().count() == rows.len(), "{with}");
    d.state_mut().model.units.comma = false;

    // A scope: right click, and the values where the pointer was, one line for each of its own.
    let scopes = d.regions()[3];
    let at = Vec2::new(scopes.left() + 200.0, scopes.center().y);
    let pick = |d: &mut Driver, key: &str| {
        d.move_to(at);
        d.frames(2);
        d.button(MouseButton::Right, ButtonState::Pressed);
        d.button(MouseButton::Right, ButtonState::Released);
        d.button_of(key);
        d.copied().concat()
    };
    let here = pick(&mut d, "ui-copy-cursor");
    let rows: Vec<&str> = here.lines().collect();
    assert!(rows.len() > 1 && rows.iter().all(|r| r.split('\t').count() == 3), "{here}");
    let all = pick(&mut d, "ui-copy-plot");
    assert!(all.lines().count() > 10 && all.lines().next().unwrap().contains('\t'), "{all}");
}

/// In the German window a field reads 1,5 and 1.5, shows a comma, and refuses with a message what could be two numbers.
#[test]
fn a_number_is_typed_and_shown_with_a_comma() {
    let mut d = Driver::of(MACHINES[0], "de");
    d.tab("ui-motion");
    let field = |d: &mut Driver| d.first_in(SETUP, Role::SpinButton);
    for (text, value) in [("0,05", 0.05), ("0.06", 0.06), ("0,0725", 0.0725)] {
        let at = field(&mut d).rect;
        d.type_into(at, text);
        d.enter();
        d.wait(text, |d| d.state().model.target[0] == value);
        assert!(d.messages().is_empty(), "{text}: {:?}", d.messages());
    }
    d.find_where("the comma shown", |w| w.role == Role::SpinButton && w.value.contains("0,07"));
    // One point with three digits behind it: in German a thousand, or not.
    let at = field(&mut d).rect;
    d.type_into(at, "1.234");
    d.enter();
    d.wait("the text refused", |d| d.messages().contains(&"ui-number-refused"));
    assert_eq!(d.state().model.target[0], 0.0725);
    // "path = value" is TOML with its point, and takes a comma for one.
    d.tab("ui-parameters");
    let (path, _) = some_parameter(&d);
    let old = d.state().model.config.f64(&path).unwrap();
    let new = (old * 1100.0).round() / 1000.0;
    let at = d.first_in(SETUP, Role::TextInput).rect;
    d.type_into(at, &format!("{path} = {}", new.to_string().replace('.', ",")));
    d.enter();
    d.wait("the value set", |d| d.state().model.config.f64(&path).ok() == Some(new));
}

/// No number field goes past the one parser and the one way to show a number.
#[test]
fn every_number_field_reads_through_the_one_parser() {
    fn sources(folder: &std::path::Path, found: &mut Vec<std::path::PathBuf>) {
        for file in std::fs::read_dir(folder).unwrap().flatten().map(|f| f.path()) {
            if file.is_dir() { sources(&file, found) } else { found.push(file) }
        }
    }
    let mut files = Vec::new();
    sources(std::path::Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/src")), &mut files);
    let mut wrong = Vec::new();
    for file in files.iter().filter(|f| !f.ends_with("usability.rs")) {
        let text = std::fs::read_to_string(file).unwrap();
        for (i, line) in text.lines().enumerate() {
            let made = ["DragValue::new(", "Slider::new("].iter().any(|made| line.contains(made));
            if made && !line.contains("custom_parser(numbers::parse)") {
                wrong.push(format!("{}:{}: {}", file.display(), i + 1, line.trim()));
            }
        }
    }
    assert!(files.len() > 40 && wrong.is_empty(), "use ui::drag and ui::slide:\n{}", wrong.join("\n"));
}

/// A recording goes to the folder for them, not to the working folder; one that cannot be written to is said, and
/// nothing is recorded.
#[test]
fn a_recording_goes_to_the_users_folder() {
    let mut d = Driver::new();
    set_recording(&mut d.state_mut(), true);
    let at = d.state().recording.as_ref().expect("a recording").dir.clone();
    assert!(at.starts_with(d.folder()) && at.is_dir(), "{}", at.display());
    assert!(!std::path::Path::new("recordings").exists());
    set_recording(&mut d.state_mut(), false);
    // Stopped before the first frame. No external process should be
    // launched, and the window must receive the writer's answer.
    d.wait("empty recording finished", |d| d.state().encodings.is_empty());
    assert!(d.messages().contains(&"ui-video-empty"), "{:?}", d.messages());
    assert!(!at.with_file_name("frames_to_mp4.py").exists());
    let file = d.folder().join("a file");
    std::fs::write(&file, "x").unwrap();
    d.state_mut().desk.set_folder(Some(file.join("below").display().to_string()));
    set_recording(&mut d.state_mut(), true);
    assert!(d.state().recording.is_none());
    d.wait("the folder refused", |d| d.messages().contains(&"ui-folder-refused"));
}

/// The settings window: what is picked there is in use at once and in the settings; a message about a file has the
/// button that shows its folder.
#[test]
fn the_settings_are_picked_used_and_kept() {
    let mut d = Driver::new();
    let body = |d: &mut Driver| {
        let mut contexts = d.app.world_mut().query::<&mut EguiContext>();
        let style = contexts.iter_mut(d.app.world_mut()).next().unwrap().get_mut().global_style();
        style.text_styles[&egui::TextStyle::Body].size
    };
    let (plain, usual) = (body(&mut d), ui::planned());
    d.chord(&[CTRL], KeyCode::Comma, ",");
    d.click(Role::CheckBox, "Colours for colour blindness");
    d.click(Role::CheckBox, "Decimal comma in CSV files and copied text");
    d.click(Role::ComboBox, "Text size");
    d.click(Role::Button, "150 %");
    d.wait("the settings", |d| d.state().panels.text == Some(1.5));
    d.button_of("ui-close");
    d.frames(3);
    assert!((body(&mut d) / plain - 1.5).abs() < 1e-3 && ui::planned() != usual);
    let kept = settings_of(d.state());
    assert_eq!((kept.text_size, kept.distinct, kept.comma), (Some(1.5), Some(true), Some(true)));
    assert_eq!(kept.folder, d.state().desk.folder);
    assert!(d.state().panels.over.is_none());

    d.state_mut().model.say(("ui-exported", "x.csv".into()));
    let folder = d.tr("ui-folder-open");
    d.find(Role::Button, &folder);
}

/// A run that crashed left a draft: it is offered at the start, and restored it is the work as it was, over an
/// unchanged file; what is discarded is gone.
#[test]
fn a_draft_is_offered_and_restored() {
    let mut d = Driver::new();
    let own = d.folder().join("own");
    let left = |name: &str| -> std::path::PathBuf {
        let mut model = Model::new(MACHINES[1], "en");
        model.inputs.assignment = name.into();
        let text = toml::to_string(&model.draft()().unwrap()).unwrap();
        let file = own.join("autosave").join(format!("{name}.toml"));
        std::fs::create_dir_all(file.parent().unwrap()).unwrap();
        std::fs::write(&file, text).unwrap();
        std::fs::write(file.with_extension("lock"), "").unwrap();
        file
    };
    let (older, newer) = (left("a"), left("b"));
    // The log of a crash that could not be told any more is told now, and only now.
    std::fs::create_dir_all(own.join("logs")).unwrap();
    std::fs::write(own.join("logs/crash-1.new.txt"), "").unwrap();
    let said = d.state_mut().desk.start(&own);
    assert_eq!(said, [("ui-crash-left", own.join("logs").join("crash-1.txt").display().to_string())]);
    assert!(sim_app::crash::left(&own.join("logs")).is_empty());
    assert_eq!(
        d.state().desk.left.iter().map(|l: &Draft| l.at.clone()).collect::<Vec<_>>(),
        [newer.clone(), older.clone()]
    );
    // A dialog finds its middle in its first frames.
    d.settle();
    d.button_of("ui-draft-drop");
    d.wait("the first gone", |d| d.state().desk.left.len() == 1);
    assert!(!newer.exists() && older.exists());
    d.settle();
    d.button_of("ui-draft-restore");
    d.wait("the machine of the draft", |d| d.state().model.entry.id == MACHINES[1].id);
    assert_eq!(d.state().model.inputs.assignment, "a");
    d.wait("the message", |d| d.messages().contains(&"ui-draft-restored"));
    // The work is this run's now: its own draft takes the place of the other's.
    d.wait("the old draft replaced", |_| !older.exists());
    let files = || std::fs::read_dir(own.join("autosave")).unwrap().count();
    assert_eq!(files(), 2, "this run's draft and its lock");
    // Ended as it should be, nothing is left.
    d.send(AppExit::Success);
    d.frames(1);
    assert_eq!(files(), 0);
}

/// The shortcuts, and that a text field keeps the keys that are its own.
#[test]
fn the_shortcuts_do_what_the_help_says() {
    let mut d = Driver::new();
    d.key(KeyCode::F1, Key::F1);
    d.wait("the help", |d| d.state().panels.over == Some(ui::Over::Help));
    for (keys, key) in crate::keys::list(&d.state().model.tr) {
        assert!(!keys.contains("key-"), "{keys}");
        let what = d.tr(key);
        assert_ne!(what, key);
        d.find_where(&what, |w| w.value == what);
    }
    d.key(KeyCode::Escape, Key::Escape);
    d.wait("the help closed", |d| d.state().panels.over.is_none());

    // Space runs and pauses, wherever the mouse is; not while a field is written in.
    d.key(KeyCode::Space, Key::Space);
    d.wait("paused", |d| d.state().model.paused);
    d.key(KeyCode::Space, Key::Space);
    d.wait("running", |d| !d.state().model.paused);
    d.tab("ui-parameters");
    let field = d.first_in(SETUP, Role::TextInput).rect;
    d.type_into(field, "a b");
    d.wait("the space in the field", |d| d.state().model.inputs.assignment == "a b");
    assert!(!d.state().model.paused);
    d.key(KeyCode::Escape, Key::Escape);

    // Saving to the file it is of, without asking; a new machine; what is picked is let go.
    let file = d.folder().join("mine.toml");
    std::fs::create_dir_all(d.folder()).unwrap();
    let name = file.display().to_string();
    d.on_window(|d| d.state_mut().model.save_config(&name));
    d.wait("saved", |d| !d.state().model.dirty());
    edit_a_parameter(&mut d);
    assert!(d.state().model.dirty());
    d.chord(&[CTRL], KeyCode::KeyS, "s");
    d.wait("saved by key", |d| !d.state().model.dirty());
    d.state_mut().panels.check = Some("motor-peak");
    d.key(KeyCode::Escape, Key::Escape);
    d.wait("the check let go", |d| d.state().panels.check.is_none());
    d.chord(&[CTRL], KeyCode::KeyN, "n");
    d.wait("the new machine's dialog", |d| d.state().model.inputs.new_machine.is_some());
    // Behind the dialog no key does anything.
    d.key(KeyCode::Space, Key::Space);
    d.chord(&[CTRL, SHIFT], KeyCode::KeyZ, "Z");
    assert!(!d.state().model.paused && d.state().panels.over.is_none());
}

/// Every control has a name a screen reader can say, on every tab and in every window, in both languages.
#[test]
fn every_control_has_a_name() {
    for lang in ["en", "de"] {
        let mut d = Driver::of(MACHINES[0], lang);
        d.state_mut().overlays.controls = true;
        d.on_window(|d| {
            let mut state = d.state_mut();
            state.model.keep_live();
            state.model.add_obstacle();
        });
        let mut nameless = std::collections::BTreeSet::new();
        let mut look = |d: &mut Driver, at: &str| {
            for (role, name, w) in controls(d) {
                if name.is_empty() {
                    nameless.insert(format!("{lang} {at}: {role:?} {:?} at {:.0?}", w.value, w.rect.min));
                }
            }
        };
        for key in ["ui-motion", "ui-effects", "ui-parameters", "ui-config"] {
            d.tab(key);
            look(&mut d, key);
        }
        let tools = [
            "ui-analysis",
            "ui-effect-views",
            "ui-search",
            "ui-design",
            "ui-project-tab",
            "ui-practice",
            "ui-cad-tab",
            "ui-path",
            "ui-trace",
            "ui-sweep-tab",
            "ui-tuning",
            "ui-runs",
            "ui-views",
            "ui-loop-tab",
        ];
        for key in tools {
            d.tab(key);
            look(&mut d, key);
        }
        for over in [ui::Over::Options, ui::Over::Help, ui::Over::Export] {
            d.state_mut().panels.over = Some(over);
            d.frames(3);
            look(&mut d, &format!("{over:?}"));
        }
        d.state_mut().panels.over = None;
        // Not the name of what stands before: the name of a target is behind its field, that of a sweep's amplitude is
        // the last in a row that goes on in the next line.
        for (tab, key) in
            [("ui-motion", "axis-z"), ("ui-analysis", "ui-analysis-samples"), ("ui-sweep-tab", "ui-sweep-amplitude")]
        {
            d.tab(tab);
            let name = d.tr(key);
            let fields = controls(&mut d);
            let found = fields.iter().any(|(role, own, _)| *role == Role::SpinButton && own.starts_with(&name));
            assert!(found, "{name} on {tab}: {fields:#?}");
        }
        d.state_mut().model.inputs.new_machine = Some(sim_app::model::NewMachine::new(0));
        d.frames(30);
        look(&mut d, "new machine");
        d.state_mut().model.inputs.new_machine = None;
        d.on_window(|d| {
            let mut state = d.state_mut();
            state.panels.simple = true;
            state.model.show_simple(true);
        });
        d.frames(10);
        look(&mut d, "simple");
        assert!(nameless.is_empty(), "{}", nameless.into_iter().collect::<Vec<_>>().join("\n"));
    }
}

/// Tab goes to every control of the expert's window that can be used, and comes round again; the one it is on is drawn
/// with a frame.
#[test]
fn the_tab_key_reaches_every_control() {
    let mut d = Driver::of(MACHINES[0], "en");
    d.chord(&[], KeyCode::Space, " ");
    d.wait("paused", |d| d.state().model.paused);
    d.tab("ui-motion");
    d.settle();
    let now = |d: &mut Driver| {
        let mut outputs = d.app.world_mut().query::<&EguiOutput>();
        let output = outputs.iter(d.app.world()).next().expect("an egui context");
        output.platform_output.accesskit_update.clone().expect("the panels for a screen reader")
    };
    let mut missing: BTreeMap<_, _> = now(&mut d)
        .nodes
        .into_iter()
        .filter(|(_, n)| n.supports_action(egui::accesskit::Action::Focus) && !n.is_disabled())
        .map(|(id, n)| (id, format!("{:?} {:?}", n.role(), widget(&n, Vec::new()))))
        .collect();
    let all = missing.len();
    for _ in 0..2 * all {
        d.key(KeyCode::Tab, Key::Tab);
        d.update();
        missing.remove(&now(&mut d).focus);
    }
    assert!(all > 60 && missing.is_empty(), "{} of {all} not reached: {missing:#?}", missing.len());
    let mut contexts = d.app.world_mut().query::<&mut EguiContext>();
    let mut context = contexts.iter_mut(d.app.world_mut()).next().unwrap();
    let style = context.get_mut().global_style();
    let (focus, rest) = (style.visuals.widgets.active, style.visuals.widgets.inactive);
    assert!(focus.bg_stroke.width >= 2.0 && focus.bg_stroke != rest.bg_stroke);
}

/// The controls of the panels, each with the name a screen reader says: its own, that of the label that names it, or its
/// hint; empty where it has none.
pub(super) fn controls(d: &mut Driver) -> Vec<(Role, String, Widget)> {
    d.frames(2);
    let mut outputs = d.app.world_mut().query::<&EguiOutput>();
    let output = outputs.iter(d.app.world()).next().expect("an egui context");
    let Some(update) = &output.platform_output.accesskit_update else { return Vec::new() };
    let text = |id: &egui::accesskit::NodeId| {
        let node = update.nodes.iter().find(|(other, _)| other == id).map(|(_, node)| node);
        node.and_then(|n| n.label().or(n.value())).unwrap_or_default().to_string()
    };
    let control = |r: Role| {
        use Role::{Button, CheckBox, ComboBox, RadioButton, Slider, SpinButton, TextInput};
        matches!(r, Button | CheckBox | ComboBox | RadioButton | Slider | SpinButton | TextInput)
    };
    let name = |node: &Node| {
        std::iter::once(node.label().unwrap_or_default().to_string())
            .chain(node.labelled_by().iter().map(text))
            .chain(node.placeholder().map(str::to_string))
            .find(|name| name.chars().any(char::is_alphanumeric))
            .unwrap_or_default()
    };
    let nodes = update.nodes.iter().map(|(_, node)| node).filter(|node| control(node.role()));
    nodes.map(|node| (node.role(), name(node), widget(node, Vec::new()))).collect()
}

/// A control's node in the panels of `context`, as a screen reader knows it.
fn node_of(d: &mut Driver, context: Entity, role: Role, label: &str) -> egui::accesskit::NodeId {
    d.eventually(&format!("{role:?} {label}"), |d| {
        let output = d.app.world().get::<EguiOutput>(context).ok_or("no egui there")?;
        let nodes = output.platform_output.accesskit_update.as_ref().map_or(&[][..], |update| &update.nodes);
        let found = nodes.iter().find(|(_, node)| node.role() == role && node.label() == Some(label));
        found.map(|(id, _)| *id).ok_or_else(|| {
            format!("{:?}", nodes.iter().filter_map(|(_, n)| Some((n.role(), n.label()?))).collect::<Vec<_>>())
        })
    })
}

/// A screen reader's "press this", as winit hands it on.
fn ask_to_press(d: &mut Driver, window: Entity, node: egui::accesskit::NodeId) {
    use bevy::winit::accessibility::{WinitActionRequestHandler, WinitActionRequestHandlers};
    let request = egui::accesskit::ActionRequest {
        action: egui::accesskit::Action::Click,
        target_tree: egui::accesskit::TreeId::ROOT,
        target_node: node,
        data: None,
    };
    let handler = std::sync::Arc::new(std::sync::Mutex::new(WinitActionRequestHandler([request].into())));
    d.app.insert_resource(WinitActionRequestHandlers([(window, handler)].into_iter().collect()));
    d.frames(3);
}

/// What a screen reader asks for is done.
#[test]
fn a_screen_reader_presses_a_button() {
    let mut d = Driver::new();
    let (window, label) = (d.window, d.tr("ui-pause"));
    let context = d.app.world_mut().query_filtered::<Entity, With<PrimaryEguiContext>>().single(d.app.world()).unwrap();
    let node = node_of(&mut d, context, Role::Button, &label);
    ask_to_press(&mut d, window, node);
    d.wait("paused", |d| d.state().model.paused);
}

/// The plots go to a window of their own and are used there, and closing it brings them back and leaves nothing of it;
/// the app stays, also with edits unsaved.
#[test]
fn the_plots_have_a_window_of_their_own() {
    let mut d = Driver::new();
    edit_a_parameter(&mut d);
    let windows = |d: &mut Driver| d.app.world_mut().query::<(Entity, &Window)>().iter(d.app.world()).count();
    let contexts = |d: &mut Driver| d.app.world_mut().query::<&EguiContext>().iter(d.app.world()).count();
    let before = d.app.world().entities().len();
    assert_eq!((windows(&mut d), contexts(&mut d)), (1, 1));
    let high = d.regions()[3].height();
    let label = d.tr("ui-plots-apart");
    d.click(Role::CheckBox, &label);
    d.eventually("the window", |d| if windows(d) == 2 { Ok(()) } else { Err(String::new()) });
    // What winit says once it is on the screen.
    let main = d.window;
    let own =
        d.app.world_mut().query_filtered::<Entity, With<plots_window::PlotsWindow>>().single(d.app.world()).unwrap();
    d.send(bevy::window::WindowCreated { window: own });
    d.eventually("its panels", |d| if contexts(d) == 2 { Ok(()) } else { Err(String::new()) });
    let context =
        d.app.world_mut().query_filtered::<Entity, With<plots_window::PlotsCamera>>().single(d.app.world()).unwrap();
    d.app.world_mut().get_mut::<EguiContext>(context).unwrap().get_mut().enable_accesskit();
    // Room for the view in the main window, and the scopes in the other.
    d.settle();
    assert!(d.regions()[3].height() < high / 2.0);
    let scopes = d.tr("ui-scopes");
    assert!(!d.has(Role::Button, &scopes));
    node_of(&mut d, context, Role::Button, &scopes);
    // A click there is taken as one in the main window is.
    let freeze = d.tr("ui-freeze");
    let node = node_of(&mut d, context, Role::CheckBox, &freeze);
    ask_to_press(&mut d, own, node);
    d.wait("frozen", |d| d.state().model.frozen.is_some());
    // Closed by its own button: only it is gone, and nothing is asked.
    d.send(bevy::window::WindowCloseRequested { window: own });
    d.eventually("the window closed", |d| if windows(d) == 1 { Ok(()) } else { Err(String::new()) });
    d.frames(3);
    assert!(!d.state().panels.apart && d.state().ask.is_none() && d.app.should_exit().is_none());
    assert_eq!((contexts(&mut d), d.app.world().entities().len()), (1, before));
    d.find(Role::Button, &scopes);
    // The main window asks as ever.
    d.send(bevy::window::WindowCloseRequested { window: main });
    d.wait("asked", |d| d.state().ask.is_some());
}

/// Two cursors are put, typed and dragged; the table says what is at them and between them.
#[test]
fn two_cursors_measure_the_scopes() {
    let mut d = Driver::new();
    d.wait("two seconds of samples", |d| d.state().model.history.len() > 2000);
    d.on_window(|d| {
        let mut state = d.state_mut();
        state.model.set_paused(true);
        state.model.set_frozen(true);
    });
    let label = d.tr("ui-cursors");
    d.click(Role::CheckBox, &label);
    d.wait("the cursors", |d| d.state().model.math.cursors.is_some());
    let (from, to) = d.state().model.scopes_span().unwrap();
    let times = |d: &Driver| d.state().model.math.cursors.unwrap();
    assert!(times(&d)[0] > from && times(&d)[1] < to && times(&d)[0] < times(&d)[1]);
    let signal = d.state().model.scopes.iter().find(|s| s.visible).unwrap().lines[0].signal;
    let line = sim_app::scope_math::LineOf::Signal(signal);
    d.wait("the figures", |d| d.state().model.math.measure(line).is_some());
    let name = d.tr("ui-cursor-integral");
    d.find_where("the figures shown", |w| w.value == name);
    d.button_of("ui-copy-table");
    let copied = d.copied().concat();
    let first = copied.lines().nth(1).unwrap_or_default().split('\t').count();
    assert!(copied.lines().next().unwrap().ends_with(&name) && first == 11, "{copied}");

    // A typed time.
    let name = d.state().model.tr.tr_arg("ui-cursor-time", "A");
    let field = d.find(Role::SpinButton, &name).rect;
    let at = ((from + 0.5) * 1000.0).round() / 1000.0;
    d.type_into(field, &at.to_string());
    d.enter();
    d.wait("the time typed", |d| times(d)[0] == at);

    // By the menu of a plot, and dragged there. The plot stands still under it.
    d.state_mut().model.math.cursors = Some([from, to]);
    d.settle();
    let row = d.state().model.tr.tr_arg("ui-cursor-time", "A");
    let here = Vec2::new(200.0, d.find(Role::SpinButton, &row).rect.bottom() + 90.0);
    let put = |d: &mut Driver, name: &str, at: Vec2| {
        d.move_to(at);
        d.frames(2);
        d.button(MouseButton::Right, ButtonState::Pressed);
        d.button(MouseButton::Right, ButtonState::Released);
        let entry = d.state().model.tr.tr_arg("ui-cursor-here", name);
        d.click(Role::Button, &entry);
        d.frames(2);
    };
    put(&mut d, "A", here);
    put(&mut d, "B", here + Vec2::new(50.0, 0.0));
    let [a, b] = times(&d);
    let per_point = (b - a) / 50.0;
    assert!(per_point > 0.0 && a > from && b < to, "{a} {b}");
    d.move_to(here + Vec2::new(50.0, 10.0));
    d.frames(2);
    d.drag(MouseButton::Left, here + Vec2::new(50.0, 10.0), Vec2::new(80.0, 0.0), 8);
    let moved = times(&d);
    assert_eq!(moved[0], a);
    assert!((moved[1] - (a + 130.0 * per_point)).abs() < 3.0 * per_point, "{moved:?}, {per_point} per point");
    // The same place is the same time as before: the plot was not dragged along.
    put(&mut d, "B", here);
    assert!((times(&d)[1] - a).abs() < 1.5 * per_point, "{:?}", times(&d));
    d.click(Role::CheckBox, &label);
    d.wait("no cursors", |d| d.state().model.math.cursors.is_none());
}

/// A formula is typed, its error named at its place, its line drawn with its unit, kept in the settings and written the
/// way the language writes numbers.
#[test]
fn a_formula_is_typed_drawn_and_kept() {
    let mut d = Driver::new();
    let label = d.tr("ui-formulas");
    d.click(Role::CheckBox, &label);
    d.button_of("ui-formula-add");
    let text = d.tr("ui-formula-text");
    let field = d.find(Role::TextInput, &text).rect;
    d.type_into(field, "2.5 * tim");
    let what = d.state().model.tr.tr_arg("formula-signal", "tim");
    let place = d.state().model.tr.tr_arg("formula-at", "7");
    d.find_where("the error at its place", |w| w.value.contains(&place) && w.value.contains(&what));
    let field = d.find(Role::TextInput, &text).rect;
    d.type_into(field, "2.5 * time");
    d.find_where("the plot with its unit", |w| w.value == "F1 [s]");
    let kept = settings_of(d.state()).formulas.unwrap();
    assert_eq!((kept[0].name.as_str(), kept[0].text.as_str(), kept[0].comma), ("F1", "2.5 * time", false));

    let mut german = Driver::of(MACHINES[0], "de");
    german.state_mut().model.math.formulas = kept;
    german.state_mut().panels.formulas = true;
    german.find_where("the text with a comma", |w| w.role == Role::TextInput && w.value == "2,5 * time");
    german.find_where("the plot", |w| w.value == "F1 [s]");
    german.button_of("ui-formula-remove");
    german.wait("the formula gone", |d| d.state().model.math.formulas.is_empty());
}
