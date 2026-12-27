//! The settings window, the offer to restore a draft, and the help with every shortcut.

use super::*;
use crate::desk::{DraftAnswer, FolderAction};
use sim_app::draft::Draft;
use sim_app::places::{self, Kind};

/// The sizes the text can have, 1 as made.
const SIZES: [f32; 8] = [0.85, 1.0, 1.15, 1.3, 1.5, 1.75, 2.0, 2.5];

/// The buttons at the end of both bars: the settings and the help.
pub fn buttons(ui: &mut Ui, model: &Model, panels: PanelState, actions: &mut Vec<Action>) {
    for (sign, key, over) in [("\u{2699}", "ui-options", Over::Options), ("?", "ui-help", Over::Help)] {
        let hint = format!("{}: {}", model.tr.tr(key), model.tr.tr(&format!("{key}-hint")));
        if named(ui.button(sign), model.tr.tr(key)).on_hover_text(hint).clicked() {
            actions.push(Action::Panels(PanelState { over: Some(over), ..panels }));
        }
    }
}

/// The settings window; `folder` is the one picked for what the app writes.
pub fn settings(
    ctx: &egui::Context,
    model: &Model,
    panels: PanelState,
    folder: Option<&str>,
    actions: &mut Vec<Action>,
) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let mut now = panels;
    let shown = egui::Modal::new("options".into()).show(ctx, |ui| {
        ui.set_width((0.9 * ui.ctx().content_rect().width()).min(560.0));
        ui.heading(tr("ui-options"));
        ui.horizontal(|ui| {
            ui.label(tr("ui-text-size"));
            let percent = |size: f32| format!("{:.0} %", size * 100.0);
            let list = ComboBox::from_id_salt("text-size").width(90.0).selected_text(percent(now.text_size()));
            let list = list.show_ui(ui, |ui| {
                for size in SIZES {
                    ui.selectable_value(&mut now.text, Some(size), percent(size));
                }
            });
            named(list.response, &tr("ui-text-size"));
        });
        ui.checkbox(&mut now.light, tr("ui-theme-light"));
        ui.checkbox(&mut now.distinct, tr("ui-distinct")).on_hover_text(tr("ui-distinct-hint"));
        ui.horizontal_wrapped(|ui| {
            for (color, key) in
                [(passing(), "ui-colour-pass"), (planned(), "ui-colour-plan"), (over_limit(), "ui-colour-limit")]
            {
                ui.label(RichText::new(format!("{} {}", sign(color), tr(key))).color(ink(color)));
            }
        });
        let mut units = model.units;
        ui.checkbox(&mut units.comma, tr("ui-comma")).on_hover_text(tr("ui-comma-hint"));
        if units != model.units {
            actions.push(Action::Units(units));
        }
        ui.horizontal_wrapped(|ui| {
            ui.checkbox(&mut now.sound, tr("ui-sound")).on_hover_text(tr("ui-sound-hint"));
            let mut percent = (now.volume() * 100.0).round();
            let slider = slide(&mut percent, 0.0..=100.0).suffix(" %").step_by(1.0);
            let slider = ui.add_enabled(now.sound, slider);
            if named(slider, &tr("ui-sound-volume")).on_hover_text(tr("ui-sound-volume")).changed() {
                now.loud = Some(percent / 100.0);
            }
        });
        ui.separator();
        ui.strong(tr("ui-folder"));
        ui.label(tr("ui-folder-hint"));
        for (kind, key, show) in [
            (Kind::Documents, "ui-folder-documents", FolderAction::Documents),
            (Kind::Videos, "ui-folder-videos", FolderAction::Videos),
        ] {
            ui.horizontal_wrapped(|ui| {
                let at = places::folder(folder, kind).map_or(tr("ui-folder-none"), |f| f.display().to_string());
                ui.label(format!("{}: {at}", tr(key)));
                if ui.small_button(tr("ui-folder-open")).on_hover_text(at).clicked() {
                    actions.push(Action::Folder(show));
                }
            });
        }
        ui.horizontal_wrapped(|ui| {
            ui.label(tr("ui-video-rate"));
            for (smooth, fps) in [false, true].into_iter().zip(sim_app::video::RATES) {
                ui.radio_value(&mut now.smooth_video, smooth, fps.to_string());
            }
        });
        ui.horizontal_wrapped(|ui| {
            if ui.button(tr("ui-folder-pick")).clicked() {
                actions.push(Action::Folder(FolderAction::Pick));
            }
            if ui.add_enabled(folder.is_some(), egui::Button::new(tr("ui-folder-reset"))).clicked() {
                actions.push(Action::Folder(FolderAction::Reset));
            }
            if ui.button(tr("ui-folder-own")).on_hover_text(tr("ui-folder-own-hint")).clicked() {
                actions.push(Action::Folder(FolderAction::Own));
            }
        });
        ui.separator();
        if ui.button(tr("ui-close")).clicked() {
            now.over = None;
        }
    });
    if shown.should_close() {
        now.over = None;
    }
    if now != panels {
        actions.push(Action::Panels(now));
    }
}

/// The work of a run that did not end properly, offered at the start.
pub fn draft(ctx: &egui::Context, model: &Model, draft: &Draft, more: usize, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    egui::Modal::new("draft".into()).show(ctx, |ui| {
        ui.set_width((0.9 * ui.ctx().content_rect().width()).min(460.0));
        ui.heading(tr("ui-draft-title"));
        let machine = sim_machines::find(&draft.machine).map_or(draft.machine.clone(), |m| tr(m.key));
        ui.label(model.tr.tr_arg("ui-draft-machine", &machine));
        if !draft.file.is_empty() {
            ui.label(model.tr.tr_arg("ui-draft-file", &draft.file));
        }
        let minutes = draft.minutes_ago();
        ui.label(match minutes {
            0..120 => model.tr.tr_arg("ui-draft-minutes", &minutes.to_string()),
            120..2880 => model.tr.tr_arg("ui-draft-hours", &(minutes / 60).to_string()),
            _ => model.tr.tr_arg("ui-draft-days", &(minutes / 1440).to_string()),
        });
        ui.label(RichText::new(tr("ui-draft-hint")).color(dim()));
        if more > 0 {
            ui.label(model.tr.tr_arg("ui-draft-more", &more.to_string()));
        }
        ui.horizontal_wrapped(|ui| {
            for (key, answer) in [
                ("ui-draft-restore", DraftAnswer::Restore),
                ("ui-draft-drop", DraftAnswer::Drop),
                ("ui-draft-later", DraftAnswer::Later),
            ] {
                if ui.button(tr(key)).clicked() {
                    actions.push(Action::Draft(answer));
                }
            }
        });
    });
}

/// The help: every shortcut (`crate::keys`), and where the guide is.
pub fn help(ctx: &egui::Context, model: &Model, panels: PanelState, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let mut close = false;
    let shown = egui::Modal::new("help".into()).show(ctx, |ui| {
        ui.set_width((0.9 * ui.ctx().content_rect().width()).min(560.0));
        ui.heading(tr("ui-help"));
        let height = 0.7 * ui.ctx().content_rect().height();
        ScrollArea::vertical().max_height(height).show(ui, |ui| {
            Grid::new("shortcuts").num_columns(2).striped(true).show(ui, |ui| {
                for (keys, key) in crate::keys::list(&model.tr) {
                    ui.strong(keys);
                    ui.add(Label::new(tr(key)).wrap());
                    ui.end_row();
                }
            });
            ui.label(tr("ui-help-more"));
        });
        close = ui.button(tr("ui-close")).clicked();
    });
    if close || shown.should_close() {
        actions.push(Action::Panels(PanelState { over: None, ..panels }));
    }
}
