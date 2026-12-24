//! The panels for a screen reader. bevy_egui tells the reader what the panels show; here every control without a name of
//! its own gets that of the label before it, and what the reader asks for (press this button, focus that field) is handed
//! to egui, which bevy_egui does not do.

use bevy::a11y::AccessibilitySystems;
use bevy::prelude::*;
use bevy::winit::accessibility::WinitActionRequestHandlers;
use bevy_egui::egui::accesskit::{Node, NodeId, Role};
use bevy_egui::input::{EguiInputEvent, WindowToEguiContextMap};
use bevy_egui::{EguiFullOutput, EguiPostUpdateSet, egui};
use std::collections::HashMap;

pub fn add(app: &mut App) {
    // Before Bevy takes them, which forgets the window they are for.
    app.add_systems(PostUpdate, forward.before(AccessibilitySystems::Update));
    app.add_systems(
        PostUpdate,
        name_controls.after(EguiPostUpdateSet::EndPass).before(EguiPostUpdateSet::ProcessOutput),
    );
}

fn forward(
    handlers: Option<Res<WinitActionRequestHandlers>>,
    contexts: Res<WindowToEguiContextMap>,
    mut events: MessageWriter<EguiInputEvent>,
) {
    for (window, handler) in handlers.iter().flat_map(|handlers| handlers.iter()) {
        let mut asked = handler.lock().unwrap_or_else(|e| e.into_inner());
        for request in asked.drain(..) {
            for &context in contexts.window_to_contexts.get(window).into_iter().flatten() {
                let event = egui::Event::AccessKitActionRequest(request.clone());
                events.write(EguiInputEvent { context, event });
            }
        }
    }
}

fn name_controls(mut outputs: Query<&mut EguiFullOutput>) {
    for mut output in &mut outputs {
        let update = output.0.as_mut().and_then(|o| o.platform_output.accesskit_update.as_mut());
        if let Some(update) = update {
            name_by_labels(update.tree.as_ref().map(|tree| tree.root), &mut update.nodes);
        }
    }
}

/// Whether a screen reader has something to say for `node` beside its value.
fn is_named(node: &Node) -> bool {
    let says = |text: Option<&str>| text.is_some_and(|text| text.contains(char::is_alphanumeric));
    says(node.label()) || says(node.placeholder()) || !node.labelled_by().is_empty()
}

/// Names every control without a name by the label before it: the panels write each name before its control, which holds
/// where a row goes on in the next line too, as a place on the screen does not.
fn name_by_labels(root: Option<NodeId>, nodes: &mut [(NodeId, Node)]) {
    use Role::{Button, CheckBox, ComboBox, RadioButton, Slider, SpinButton, TextInput};
    let at: HashMap<NodeId, usize> = nodes.iter().enumerate().map(|(i, (id, _))| (*id, i)).collect();
    // The nodes still to visit, the next one last: a tree walked in the order a reader reads it.
    let mut open: Vec<NodeId> = root.into_iter().collect();
    let mut before = String::new();
    while let Some(i) = open.pop().and_then(|id| at.get(&id)) {
        let node = &mut nodes[*i].1;
        open.extend(node.children().iter().rev());
        let control =
            matches!(node.role(), Button | CheckBox | ComboBox | RadioButton | Slider | SpinButton | TextInput);
        match node.value() {
            Some(text) if node.role() == Role::Label && text.contains(char::is_alphabetic) => {
                before = text.trim_end_matches(':').to_string();
            }
            _ if control && !is_named(node) && !before.is_empty() => node.set_label(before.as_str()),
            _ => {}
        }
    }
}
