//! The plots of the bottom panel in a window of their own, for a second screen. What is done there is done by the main
//! window's code in its next frame (`Plots::asked`). While it is closed there is no window, no camera and no egui
//! context of it.

use crate::ui::{self, Action, PanelState};
use crate::{State, keys, single_threaded};
use bevy::camera::RenderTarget;
use bevy::camera::visibility::RenderLayers;
use bevy::ecs::schedule::ScheduleLabel;
use bevy::prelude::*;
use bevy::render::view::screenshot::Screenshot;
use bevy::window::{PresentMode, WindowCloseRequested, WindowCreated, WindowRef};
use bevy_egui::{EguiContext, EguiSchedule, egui};

#[derive(ScheduleLabel, Clone, Debug, PartialEq, Eq, Hash)]
pub struct PlotsPass;

#[derive(Component)]
pub struct PlotsWindow;

/// The window's camera, and the look its egui was last given.
#[derive(Component)]
pub struct PlotsCamera {
    window: Entity,
    look: Option<PanelState>,
}

/// What the main window has from this one.
#[derive(Default)]
pub struct Plots {
    /// What was asked for there since the last frame.
    pub asked: Vec<Action>,
    /// A text field there is being written in: a number half typed is not refused yet.
    pub writing: bool,
    window: Option<(Entity, f32)>,
}

impl Plots {
    /// What a picture of a plot there is taken of, and its pixels per point.
    pub fn picture(&self) -> Option<(Screenshot, f32)> {
        self.window.map(|(window, scale)| (Screenshot::window(window), scale))
    }
}

pub fn add(app: &mut App) {
    app.add_systems(Update, keep.before(crate::SceneSystems)).add_systems(PlotsPass, show);
    app.edit_schedule(PlotsPass, single_threaded);
}

/// Opens and closes the window as `PanelState::apart` says; closed by its own button, the plots go back.
fn keep(
    mut commands: Commands,
    mut state: ResMut<State>,
    windows: Query<Entity, With<PlotsWindow>>,
    cameras: Query<(Entity, &PlotsCamera)>,
    mut created: MessageReader<WindowCreated>,
    mut closed: MessageReader<WindowCloseRequested>,
) {
    if closed.read().any(|c| windows.contains(c.window)) {
        state.panels.apart = false;
    }
    let wanted = state.panels.apart && !state.panels.simple;
    match windows.iter().next() {
        None if wanted => {
            let title = state.model.tr.tr("ui-plots-window-title").to_string();
            // Only the main window waits for its screen: with both waiting each would halve the other's rate.
            let present_mode = PresentMode::AutoNoVsync;
            commands.spawn((
                PlotsWindow,
                Window { title, resolution: (1100u32, 700u32).into(), present_mode, ..default() },
            ));
        }
        Some(window) if !wanted => {
            state.plots = Plots::default();
            cameras.iter().for_each(|(camera, _)| commands.entity(camera).despawn());
            commands.entity(window).despawn();
        }
        _ => {}
    }
    // Not before the window is there: a screen reader is only told of an egui context made after it.
    for window in created.read().map(|c| c.window).filter(|w| wanted && windows.contains(*w)) {
        commands.spawn((
            PlotsCamera { window, look: None },
            Camera2d,
            RenderLayers::none(),
            Msaa::Off,
            RenderTarget::Window(WindowRef::Entity(window)),
            EguiSchedule::new(PlotsPass),
        ));
    }
}

fn show(
    mut contexts: Query<(&mut EguiContext, &mut PlotsCamera)>,
    windows: Query<&Window, With<PlotsWindow>>,
    mut state: ResMut<State>,
) {
    let Ok((mut context, mut camera)) = contexts.single_mut() else { return };
    let Ok(window) = windows.get(camera.window) else { return };
    let (ctx, state) = (context.get_mut(), &mut *state);
    if !camera.look.is_some_and(|look| look.looks_like(state.panels)) {
        ui::apply_theme(ctx, state.panels);
        camera.look = Some(state.panels);
    }
    state.plots.window = Some((camera.window, window.scale_factor()));
    let mut actions = Vec::new();
    let mut root = egui::Ui::new(
        ctx.clone(),
        "root".into(),
        egui::UiBuilder::new().layer_id(egui::LayerId::background()).max_rect(ctx.viewport_rect()),
    );
    egui::CentralPanel::default()
        .frame(egui::Frame::new().fill(ui::graphite()).inner_margin(egui::Margin::same(10)))
        .show(&mut root, |ui| ui::scopes(ui, &state.model, state.timeline, state.panels, &mut actions));
    if state.ask.is_none() && state.desk.left.is_empty() {
        let span = state.recorded.front().zip(state.recorded.back()).map(|((first, _), (last, _))| (*first, *last));
        keys::pressed(
            ctx,
            &state.model,
            state.panels,
            state.timeline,
            (state.overlays, state.measure.is_some()),
            span,
            &mut actions,
        );
    }
    state.plots.writing = ctx.text_edit_focused();
    state.plots.asked.append(&mut actions);
}
