//! The "Export FMU" dialog: the machine and config shown as a co-simulation FMU, with what goes into it.

use super::{Action, dim, ink};
use bevy_egui::egui::{self, Grid, RichText, ScrollArea, TextEdit};
use sim_app::model::{Model, Package};

/// The dialog over everything else while `inputs.fmu` holds it. Export asks for the file; Cancel, Escape or a click beside it
/// closes the dialog.
pub fn window(ctx: &egui::Context, model: &Model, actions: &mut Vec<Action>) {
    let Some(mut form) = model.inputs.fmu.clone() else { return };
    let tr = |key: &str| model.tr.tr(key).to_string();
    let mut close = false;
    let shown = egui::Modal::new("fmu".into()).show(ctx, |ui| {
        ui.set_width(620.0);
        ui.heading(tr("ui-fmu-title"));
        ui.label(RichText::new(tr("ui-fmu-intro")).color(dim()));
        let config = if model.file.is_empty() { tr("report-default-config") } else { model.file.clone() };
        ui.label(format!("{} · {config}", tr(model.entry.key)));
        ui.horizontal(|ui| {
            ui.label(tr("ui-fmu-version"));
            ui.radio_value(&mut form.fmi3, false, tr("ui-fmu-fmi2"));
            ui.radio_value(&mut form.fmi3, true, tr("ui-fmu-fmi3"));
        });
        Grid::new("fmu-signature").num_columns(2).show(ui, |ui| {
            for (key, text) in [
                ("ui-fmu-author", &mut form.author),
                ("ui-fmu-model-version", &mut form.version),
                ("ui-fmu-licence", &mut form.licence),
                ("ui-fmu-shell", &mut form.shell),
            ] {
                let name = ui.label(tr(key));
                let field = ui.add(TextEdit::singleline(text).desired_width(360.0)).labelled_by(name.id);
                if key == "ui-fmu-shell" {
                    field.on_hover_text(tr("ui-fmu-shell-hint"));
                }
                ui.end_row();
            }
        });
        match model.fmu_content() {
            None => {
                ui.spinner();
            }
            Some(Err((key, detail))) => {
                ui.colored_label(ink(super::over_limit()), model.tr.tr_arg(key, detail));
            }
            Some(Ok(variables)) => contents(ui, model, variables),
        }
        ui.add_space(6.0);
        ui.horizontal(|ui| {
            let ready = matches!(model.fmu_content(), Some(Ok(_))) && !model.fmu_running();
            let mut offer = |key: &str, ready: bool, package: Package| {
                if ui.add_enabled(ready, egui::Button::new(tr(key))).clicked() {
                    actions.push(Action::ExportFmu(package));
                }
            };
            offer("ui-fmu-write", ready, Package::Fmu);
            offer("ui-fmu-write-shell", ready && !form.shell.trim().is_empty(), Package::Shell);
            close |= ui.button(tr("ui-new-cancel")).clicked();
        });
    });
    close |= shown.should_close();
    let mut inputs = model.inputs.clone();
    inputs.fmu = (!close).then_some(form);
    if inputs != model.inputs {
        actions.push(Action::Inputs(inputs));
    }
}

/// The FMU's inputs, outputs and parameters, each group with its count: name, unit and what it is.
fn contents(ui: &mut egui::Ui, model: &Model, variables: &[sim_fmi::Variable]) {
    let height = 0.35 * ui.ctx().content_rect().height();
    ScrollArea::vertical().id_salt("fmu-scroll").max_height(height).auto_shrink([false, true]).show(ui, |ui| {
        for (key, causality) in
            [("ui-fmu-inputs", "input"), ("ui-fmu-outputs", "output"), ("ui-fmu-parameters", "parameter")]
        {
            let group: Vec<_> = variables.iter().filter(|v| v.causality() == causality).collect();
            let title = model.tr.tr_arg(key, &group.len().to_string());
            egui::CollapsingHeader::new(title).id_salt(key).default_open(causality == "input").show(ui, |ui| {
                Grid::new(key).num_columns(3).striped(true).show(ui, |ui| {
                    for v in group {
                        ui.label(RichText::new(&v.name).monospace());
                        ui.label(&v.unit);
                        ui.add(egui::Label::new(&v.description).truncate()).on_hover_text(&v.description);
                        ui.end_row();
                    }
                });
            });
        }
    });
}
