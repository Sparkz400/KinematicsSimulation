//! The commissioning tab: stopping, safety distance, performance level, cables and cabinet, supply networks, accuracy, measuring runs with
//! how exact the model is, the geometry from measured poses, the tolerances and the velocity loops tuned (`sim_app::practice`).

use super::*;
use sim_app::design::TakeOver;
use sim_app::practice::{File, PracticeAction, PracticeForm};
use sim_app::search_views::ViewJob;
use sim_components::practice;

pub(super) fn tab(ui: &mut Ui, model: &Model, inputs: &mut Inputs, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let form = &mut inputs.practice;

    ui.horizontal_wrapped(|ui| {
        let name = ui.label(tr("ui-practice-samples"));
        ui.add(drag(&mut form.samples).range(0..=1000))
            .labelled_by(name.id)
            .on_hover_text(tr("ui-practice-samples-hint"));
    });

    ui.separator();
    head(ui, model, "safety-title", "ui-practice-safety-hint");
    settings(ui, model, "safety", actions);
    ui.horizontal_wrapped(|ui| {
        let name = ui.label(tr("ui-practice-stops"));
        ui.add(drag(&mut form.stops).range(2..=200)).labelled_by(name.id);
        ui.checkbox(&mut form.worst, tr("ui-practice-worst")).on_hover_text(tr("ui-practice-worst-hint"));
    });
    run(ui, model, ViewJob::Safety, "ui-practice-safety-run", actions);
    result(ui, model, ViewJob::Safety, form, actions);
    run(ui, model, ViewJob::Stop, "ui-practice-stop-run", actions);
    result(ui, model, ViewJob::Stop, form, actions);

    ui.separator();
    head(ui, model, "performance-title", "ui-practice-performance-hint");
    for table in ["stop_function", "stop_input", "stop_logic", "stop_output"] {
        settings(ui, model, table, actions);
    }
    run(ui, model, ViewJob::Performance, "ui-practice-performance-run", actions);
    result(ui, model, ViewJob::Performance, form, actions);

    ui.separator();
    head(ui, model, "contact-title", "ui-practice-contact-hint");
    settings(ui, model, "body_contact", actions);
    run(ui, model, ViewJob::Contact, "ui-practice-contact-run", actions);
    result(ui, model, ViewJob::Contact, form, actions);

    ui.separator();
    head(ui, model, "electrics-title", "ui-practice-electrics-hint");
    settings(ui, model, "wiring", actions);
    settings(ui, model, "cabinet", actions);
    run(ui, model, ViewJob::Electrics, "ui-practice-electrics-run", actions);
    result(ui, model, ViewJob::Electrics, form, actions);

    ui.separator();
    head(ui, model, "networks-title", "ui-practice-networks-hint");
    settings(ui, model, "mains", actions);
    settings(ui, model, "supply_24v", actions);
    run(ui, model, ViewJob::Networks, "ui-practice-networks-run", actions);
    result(ui, model, ViewJob::Networks, form, actions);

    ui.separator();
    head(ui, model, "accuracy-title", "ui-practice-accuracy-hint");
    run(ui, model, ViewJob::Accuracy, "ui-practice-accuracy-run", actions);
    result(ui, model, ViewJob::Accuracy, form, actions);

    ui.separator();
    head(ui, model, "measure-title", "ui-practice-measure-hint");
    if ui.button(tr("ui-practice-runs-write")).clicked() {
        actions.push(Action::Practice(PracticeAction::WriteRuns));
    }
    for (file, text, key) in [
        (File::Fit, &mut form.fit_file, "ui-practice-fit-file"),
        (File::Check, &mut form.check_files, "ui-practice-check-files"),
        (File::Map, &mut form.map_file, "ui-practice-map-file"),
    ] {
        file_field(ui, model, file, text, key, actions);
    }
    run(ui, model, ViewJob::Measure, "ui-practice-measure-run", actions);
    result(ui, model, ViewJob::Measure, form, actions);

    ui.separator();
    head(ui, model, "calibrate-title", "ui-practice-calibrate-hint");
    ui.horizontal_wrapped(|ui| {
        let name = ui.label(tr("ui-practice-poses"));
        ui.add(drag(&mut form.poses).range(3..=500)).labelled_by(name.id);
        if ui.button(tr("ui-practice-poses-write")).clicked() {
            actions.push(Action::Practice(PracticeAction::WritePoses));
        }
    });
    file_field(ui, model, File::Poses, &mut form.poses_file, "ui-practice-poses-file", actions);
    ui.checkbox(&mut form.known_frame, tr("ui-practice-known-frame"));
    run(ui, model, ViewJob::Calibrate, "ui-practice-calibrate-run", actions);
    result(ui, model, ViewJob::Calibrate, form, actions);

    ui.separator();
    head(ui, model, "tolerances-title", "ui-practice-tolerances-hint");
    settings(ui, model, "tolerances", actions);
    run(ui, model, ViewJob::Tolerances, "ui-practice-tolerances-run", actions);
    result(ui, model, ViewJob::Tolerances, form, actions);
    for (kind, title, name) in [
        (ViewJob::CoupledMargins, "mimo-title", "mimo"),
        (ViewJob::Tune, "tune-title", "tune"),
        (ViewJob::Strength, "strength-title", "strength"),
        (ViewJob::FullPhysics, "full-title", "full"),
    ] {
        ui.separator();
        head(ui, model, title, &format!("ui-practice-{name}-hint"));
        if kind == ViewJob::Tune {
            ui.horizontal_wrapped(|ui| {
                for (key, value, unit) in [
                    ("ui-practice-tune-phase", &mut form.tune.phase_margin_deg, "°"),
                    ("ui-practice-tune-gain", &mut form.tune.gain_margin_db, " dB"),
                ] {
                    let name = ui.label(tr(key));
                    ui.add(drag(value).range(1.0..=80.0).speed(0.5).suffix(unit)).labelled_by(name.id);
                }
                ui.checkbox(&mut form.tune.notch, tr("ui-practice-tune-notch"));
            });
        }
        run(ui, model, kind, &format!("ui-practice-{name}-run"), actions);
        result(ui, model, kind, form, actions);
    }
}

fn head(ui: &mut Ui, model: &Model, title: &str, hint: &str) {
    ui.strong(model.tr.tr(title));
    ui.add(Label::new(RichText::new(model.tr.tr(hint)).color(dim())).wrap());
}

fn run(ui: &mut Ui, model: &Model, kind: ViewJob, key: &str, actions: &mut Vec<Action>) {
    if model.views.running(kind) {
        ui.spinner();
    } else if ui.button(model.tr.tr(key)).clicked() {
        actions.push(Action::RunView(kind));
    }
}

fn file_field(ui: &mut Ui, model: &Model, file: File, text: &mut String, key: &str, actions: &mut Vec<Action>) {
    ui.horizontal_wrapped(|ui| {
        let name = ui.label(model.tr.tr(key));
        ui.add(TextEdit::singleline(text).desired_width(200.0)).labelled_by(name.id);
        if ui.button(model.tr.tr("ui-project-pick")).clicked() {
            actions.push(Action::Practice(PracticeAction::Pick(file)));
        }
    });
}

/// The settings of `table` (`practice.toml` with what the config says over it), each an edit of the config.
fn settings(ui: &mut Ui, model: &Model, table: &str, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    egui::CollapsingHeader::new(tr(&format!("ui-practice-{table}"))).id_salt(("practice", table)).show(ui, |ui| {
        Grid::new(("practice-settings", table)).striped(true).show(ui, |ui| {
            for key in practice::keys().into_iter().filter(|k| k.split('.').next() == Some(table)) {
                let Ok(value) = practice::value(&model.config, &key) else { continue };
                let name = ui.label(tr(&format!("practice-{}", key.replace('.', "-")))).on_hover_text(&key);
                let mut set = |value| actions.push(Action::Param(key.clone(), value));
                match value {
                    Value::Boolean(mut on) => {
                        if ui.checkbox(&mut on, "").labelled_by(name.id).changed() {
                            set(Value::Boolean(on));
                        }
                    }
                    Value::Integer(mut n) => {
                        if ui.add(drag(&mut n).range(0..=100)).labelled_by(name.id).changed() {
                            set(Value::Integer(n));
                        }
                    }
                    Value::Float(mut x) => {
                        let speed = if x == 0.0 { 1e-3 } else { x.abs() * 0.01 };
                        let field = drag(&mut x).speed(speed).max_decimals(6).range(0.0..=f64::MAX);
                        if ui.add(field).labelled_by(name.id).changed() {
                            set(Value::Float(x));
                        }
                    }
                    Value::String(word) => {
                        let shown = |word: &str| practice::choice_text(&model.tr, word);
                        ComboBox::from_id_salt(&key).selected_text(shown(&word)).show_ui(ui, |ui| {
                            for choice in practice::choices(&key) {
                                if ui.selectable_label(word == *choice, shown(choice)).clicked() {
                                    set(Value::String(choice.to_string()));
                                }
                            }
                        });
                    }
                    // One value per motor: in the config file.
                    other => drop(ui.label(other.to_string())),
                }
                ui.end_row();
            }
        });
    });
}

fn result(ui: &mut Ui, model: &Model, kind: ViewJob, form: &PracticeForm, actions: &mut Vec<Action>) {
    let Some(study) = model.views.studied(kind) else { return };
    let tr = |key: &str| model.tr.tr(key).to_string();
    let name = format!("{kind:?}");
    let current = study.current(&model.config, form);
    if !current {
        ui.colored_label(ink(noted()), tr("ui-analysis-outdated"));
    }
    let (titles, rows) = study.findings.table(&model.tr);
    let copied = || std::iter::once(titles.clone()).chain(rows.iter().map(|(cells, _)| cells.clone())).collect();
    copy_button(ui, model, "ui-copy-table", copied);
    ScrollArea::horizontal().id_salt(("study", &name)).show(ui, |ui| {
        Grid::new(("findings", &name)).striped(true).max_col_width(230.0).show(ui, |ui| {
            titles.into_iter().for_each(|title| drop(ui.weak(title)));
            ui.end_row();
            for (cells, failed) in rows {
                for (i, cell) in cells.into_iter().enumerate() {
                    let cell = numbers::shown(&cell);
                    if failed {
                        let sign = if i == 0 { format!("{} ", sign(over_limit())) } else { String::new() };
                        ui.colored_label(ink(over_limit()), format!("{sign}{cell}"));
                    } else {
                        ui.label(cell);
                    }
                }
                ui.end_row();
            }
        });
    });
    for (i, shown) in study.findings.shown_plots(&model.tr).into_iter().enumerate() {
        ui.label(&shown.title);
        plot(("finding", &name, i))
            .height(170.0)
            .legend(egui_plot::Legend::default())
            .x_axis_label(shown.x_label)
            .y_axis_label(shown.y_label)
            .allow_scroll(false)
            .show(ui, |ui| {
                for (k, (name, points, dots)) in shown.series.into_iter().enumerate() {
                    let colour = ink(colours()[k % colours().len()]);
                    if dots {
                        ui.points(Points::new(name, points).color(colour).radius(2.5));
                    } else {
                        shapes(ui, &points, colour);
                        ui.line(Line::new(name, points).color(colour));
                    }
                }
            });
    }
    for note in study.findings.note_texts(&model.tr) {
        ui.add(Label::new(RichText::new(numbers::shown(&note)).color(dim())).wrap());
    }
    ui.horizontal_wrapped(|ui| {
        if study.found.is_some() {
            let take = ui.add_enabled(current, egui::Button::new(tr("ui-practice-take")));
            if take.on_hover_text(tr("ui-practice-take-hint")).clicked() {
                actions.push(Action::TakeOver(TakeOver::Study(kind)));
            }
        }
        if ui.button(tr("ui-practice-report")).clicked() {
            actions.push(Action::Practice(PracticeAction::Report(kind)));
        }
    });
}
