//! The window's shortcuts, once for the keys and once for the help (`ui::options::help`). A key a text field could want
//! is the field's as long as one is written in; Ctrl+S, Ctrl+O and Ctrl+N are nobody's, and work there too.

use crate::ui::{Action, Over, Overlays, PanelState, Timeline};
use bevy_egui::egui::{self, Key, Modifiers};
use sim_app::model::{Draw, Inputs, Model, NewMachine};
use sim_core::Translations;

#[derive(Debug, Clone, Copy, PartialEq)]
enum What {
    Save,
    SaveAs,
    Open,
    New,
    Undo,
    Redo,
    Settings,
    Help,
    RunPause,
    /// What is picked or being placed is let go. A dialog's Escape is its own.
    Leave,
    /// What looks into the 3D view (`ui::inspect`).
    Section,
    Measure,
    Hide,
    Isolate,
    ShowAll,
    Follow,
    SaveView,
    Export,
}

struct Shortcut {
    keys: (Modifiers, Key),
    what: What,
    /// The key of what it does, in the help.
    help: &'static str,
    /// It works while a text field is written in.
    writing: bool,
    /// Only with the expert's panels: the simple mode shows no files and no messages about them.
    expert: bool,
}

const CTRL: Modifiers = Modifiers::COMMAND;
const CTRL_SHIFT: Modifiers = Modifiers::COMMAND.plus(Modifiers::SHIFT);

const fn of(keys: (Modifiers, Key), what: What, help: &'static str, writing: bool, expert: bool) -> Shortcut {
    Shortcut { keys, what, help, writing, expert }
}

/// Those with more modifiers first: Ctrl+Z also fits Ctrl+Shift+Z.
const SHORTCUTS: [Shortcut; 19] = [
    of((CTRL_SHIFT, Key::S), What::SaveAs, "key-save-as", true, true),
    of((CTRL, Key::S), What::Save, "key-save", true, true),
    of((CTRL, Key::O), What::Open, "key-open", true, true),
    of((CTRL, Key::N), What::New, "key-new", true, true),
    of((CTRL_SHIFT, Key::Z), What::Redo, "key-redo", false, false),
    of((CTRL, Key::Y), What::Redo, "key-redo", false, false),
    of((CTRL, Key::Z), What::Undo, "key-undo", false, false),
    of((CTRL, Key::E), What::Export, "key-export", true, true),
    of((CTRL, Key::Comma), What::Settings, "key-settings", true, false),
    of((Modifiers::NONE, Key::F1), What::Help, "key-help", true, false),
    of((Modifiers::NONE, Key::Space), What::RunPause, "key-run", false, false),
    of((Modifiers::NONE, Key::Escape), What::Leave, "key-leave", false, false),
    of((Modifiers::NONE, Key::X), What::Section, "key-section", false, true),
    of((Modifiers::NONE, Key::M), What::Measure, "key-measure", false, true),
    of((Modifiers::SHIFT, Key::H), What::ShowAll, "key-show-all", false, true),
    of((Modifiers::NONE, Key::H), What::Hide, "key-hide", false, true),
    of((Modifiers::NONE, Key::I), What::Isolate, "key-isolate", false, true),
    of((Modifiers::NONE, Key::F), What::Follow, "key-follow", false, true),
    of((Modifiers::NONE, Key::V), What::SaveView, "key-save-view", false, true),
];

/// The views saved of the machine, first to ninth.
const VIEWS: [Key; 9] =
    [Key::Num1, Key::Num2, Key::Num3, Key::Num4, Key::Num5, Key::Num6, Key::Num7, Key::Num8, Key::Num9];

/// What works by itself, by egui or by the 3D view, and is worth knowing: the names of the keys, and what they do.
const ELSEWHERE: [(&[&str], &str); 7] = [
    (&["key-name-digits"], "key-show-view"),
    (&["key-name-ctrl", "C", "X", "V"], "key-clipboard"),
    (&["key-name-tab"], "key-tab"),
    (&["key-name-enter"], "key-enter"),
    (&["key-name-arrows"], "key-arrows"),
    (&["key-name-arrows"], "key-slider"),
    (&["key-name-escape"], "key-dialog"),
];

/// The help's rows: the keys, and the key of what they do.
pub fn list(tr: &Translations) -> Vec<(String, &'static str)> {
    let name = |key: Key| match key {
        Key::Space => tr.tr("key-name-space").to_string(),
        Key::Escape => tr.tr("key-name-escape").to_string(),
        Key::Comma => ",".to_string(),
        key => key.name().to_string(),
    };
    let own = SHORTCUTS.iter().map(|s| {
        let held = [(s.keys.0.command, "key-name-ctrl"), (s.keys.0.shift, "key-name-shift")];
        let mut keys: Vec<String> = held.iter().filter(|h| h.0).map(|h| tr.tr(h.1).to_string()).collect();
        keys.push(name(s.keys.1));
        (keys.join("+"), s.help)
    });
    let named = |part: &&str| if part.len() > 1 { tr.tr(part).to_string() } else { part.to_string() };
    let others = ELSEWHERE.iter().map(|(keys, help)| match keys {
        [held, rest @ ..] if !rest.is_empty() => (format!("{}+{}", named(held), rest.join("/")), *help),
        keys => (keys.iter().map(named).collect(), *help),
    });
    own.chain(others).collect()
}

/// Turns the shortcuts pressed into actions. `span` is the time recorded, where there is a timeline.
pub fn pressed(
    ctx: &egui::Context,
    model: &Model,
    panels: PanelState,
    timeline: Timeline,
    (overlays, measuring): (Overlays, bool),
    span: Option<(f64, f64)>,
    actions: &mut Vec<Action>,
) {
    // Behind a dialog nothing is done by key: its own answers come first.
    if model.inputs.new_machine.is_some() || panels.over.is_some() || egui::Popup::is_any_open(ctx) {
        return;
    }
    let (writing, focused) = (ctx.text_edit_focused(), ctx.memory(|m| m.focused().is_some()));
    for s in SHORTCUTS.iter().filter(|s| (s.writing || !writing) && !(s.expert && panels.simple)) {
        // Space presses the button that has the keyboard, Escape takes it away: egui's own.
        if focused && s.keys.0 == Modifiers::NONE && s.keys.1 != Key::F1 {
            continue;
        }
        if ctx.input_mut(|i| i.consume_key(s.keys.0, s.keys.1)) {
            actions.extend(action(s.what, model, panels, timeline, (overlays, measuring), span));
        }
    }
    if !writing && !focused && !panels.simple {
        let shown = VIEWS.iter().position(|key| ctx.input_mut(|i| i.consume_key(Modifiers::NONE, *key)));
        actions.extend(shown.map(Action::ShowView));
    }
}

fn action(
    what: What,
    model: &Model,
    panels: PanelState,
    timeline: Timeline,
    (overlays, measuring): (Overlays, bool),
    span: Option<(f64, f64)>,
) -> Option<Action> {
    // The schematic's own steps while it is open.
    let drawing = model.drawing.is_some();
    Some(match what {
        What::Save => Action::Save,
        What::SaveAs => Action::SaveConfig(true),
        What::Open => Action::OpenConfig(true),
        What::New => Action::Inputs(Inputs { new_machine: Some(NewMachine::new(0)), ..model.inputs.clone() }),
        What::Undo if drawing => Action::Draw(Draw::Undo),
        What::Redo if drawing => Action::Draw(Draw::Redo),
        What::Undo => Action::Undo,
        What::Redo => Action::Redo,
        What::Settings => Action::Panels(PanelState { over: Some(Over::Options), ..panels }),
        What::Help => Action::Panels(PanelState { over: Some(Over::Help), ..panels }),
        What::Export => Action::Panels(PanelState { over: Some(Over::Export), ..panels }),
        // What runs in the view stops: the replay where the timeline shows the past, else the machine.
        What::RunPause => match span {
            Some(span) if timeline.time.is_some() => Action::Timeline(timeline.toggled(span)),
            _ => Action::Pause(!model.paused),
        },
        What::Section => Action::Section,
        What::Measure => Action::Measure((!measuring).then(Default::default)),
        What::Hide => Action::HidePicked,
        What::Isolate => Action::IsolatePicked,
        What::ShowAll => Action::Shown(Default::default()),
        What::Follow => Action::Overlays(Overlays { follow: !overlays.follow, ..overlays }),
        What::SaveView => Action::SaveView(String::new()),
        What::Leave if measuring => Action::Measure(None),
        What::Leave if panels.place => Action::Panels(PanelState { place: false, place_after: None, ..panels }),
        What::Leave if panels.part.is_some() => Action::Panels(PanelState { part: None, ..panels }),
        What::Leave if panels.check.is_some() => Action::Panels(PanelState { check: None, ..panels }),
        What::Leave => return None,
    })
}
