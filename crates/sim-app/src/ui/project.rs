//! The project tab: a customer's project (`sim_app::project`), its variants beside its requirements.

use super::*;
use sim_app::design::TakeOver;
use sim_app::project::ProjectAction;
use sim_app::search_views::ViewJob;
use sim_components::project::{VARIANT_STATUS, met_key, money};

pub(super) fn tab(ui: &mut Ui, model: &Model, inputs: &mut Inputs, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    ui.strong(tr("ui-project"));
    ui.weak(tr("ui-project-hint"));
    ui.horizontal_wrapped(|ui| {
        let name = ui.label(tr("ui-project-folder"));
        ui.add(TextEdit::singleline(&mut inputs.project.folder).desired_width(230.0)).labelled_by(name.id);
        if ui.button(tr("ui-project-pick")).clicked() {
            actions.push(Action::Project(ProjectAction::Pick));
        }
    });
    ui.horizontal_wrapped(|ui| {
        if model.views.running(ViewJob::Project) {
            job_bar(ui, model, JobRef::View(ViewJob::Project), 100.0, actions);
        } else if ui.button(tr("ui-project-run")).clicked() {
            actions.push(Action::RunView(ViewJob::Project));
        }
        if ui.button(tr("ui-project-new")).on_hover_text(tr("ui-project-new-hint")).clicked() {
            actions.push(Action::Project(ProjectAction::New));
        }
    });
    ui.horizontal_wrapped(|ui| {
        let name = ui.label(tr("ui-project-name"));
        ui.add(TextEdit::singleline(&mut inputs.project.name).desired_width(140.0)).labelled_by(name.id);
        let named = !inputs.project.name.trim().is_empty() && !inputs.project.folder.trim().is_empty();
        let add = ui.add_enabled(named, egui::Button::new(tr("ui-project-add")));
        if add.on_hover_text(tr("ui-project-add-hint")).clicked() {
            actions.push(Action::Project(ProjectAction::Add));
        }
    });
    let Some(opened) = &model.views.project else { return };
    let project = &opened.project;
    ui.separator();
    let customer = if project.customer.is_empty() { String::new() } else { format!(" · {}", project.customer) };
    let status = tr(&format!("project-status-{}", project.status));
    ui.add(Label::new(format!("{}{customer} · {status}", project.name)).wrap());
    if project.variants.is_empty() {
        ui.weak(tr("ui-project-empty"));
        return;
    }
    // One column per variant, one row per requirement: the variants stand side by side.
    let colour = |ok: Option<bool>| match ok {
        Some(true) => passing(),
        Some(false) => over_limit(),
        None => noted(),
    };
    let currency = project.prices.as_ref().map_or("", |p| p.currency.as_str());
    copy_button(ui, model, "ui-copy-table", || {
        let row = |head: String, cell: &dyn Fn(usize) -> String| {
            std::iter::once(head).chain((0..project.variants.len()).map(cell)).collect::<Vec<_>>()
        };
        let checks = |i: usize| match &opened.checked[i].facts {
            Err(_) => tr("ui-project-not-run"),
            Ok(facts) => tr(met_key(facts.judgement())),
        };
        let mut rows = vec![
            row(String::new(), &|i| project.variants[i].name.clone()),
            row(tr("ui-project-status"), &|i| tr(&format!("variant-status-{}", project.variants[i].status))),
            row(tr("ui-project-checks"), &checks),
        ];
        for (k, r) in project.requirements.iter().enumerate() {
            let held = |i: usize| opened.checked[i].held[k].value.map_or("–".into(), |v| r.with_unit(v));
            rows.push(row(r.name.clone(), &held));
        }
        rows
    });
    ScrollArea::horizontal().id_salt("project-table").show(ui, |ui| {
        Grid::new("project").striped(true).spacing(vec2(14.0, 5.0)).show(ui, |ui| {
            ui.label("");
            for v in &project.variants {
                ui.strong(&v.name).on_hover_text(&v.note);
            }
            ui.end_row();
            ui.weak(tr("ui-project-status"));
            for (i, v) in project.variants.iter().enumerate() {
                let named = |status: &str| tr(&format!("variant-status-{status}"));
                ComboBox::from_id_salt(("variant", i)).selected_text(named(&v.status)).width(90.0).show_ui(ui, |ui| {
                    for status in VARIANT_STATUS {
                        if ui.selectable_label(v.status == status, named(status)).clicked() && v.status != status {
                            actions.push(Action::Project(ProjectAction::Status(i, status)));
                        }
                    }
                });
            }
            ui.end_row();
            ui.weak(tr("report-machine-name"));
            for v in &project.variants {
                ui.label(sim_machines::translations(model.lang, v.entry).tr(v.entry.key));
            }
            ui.end_row();
            ui.weak(tr("ui-project-checks"));
            for (v, c) in project.variants.iter().zip(&opened.checked) {
                match &c.facts {
                    Err(e) => drop(ui.colored_label(ink(over_limit()), tr("ui-project-not-run")).on_hover_text(e)),
                    Ok(facts) if facts.judgement().is_none() => {
                        let texts = sim_machines::translations(model.lang, v.entry);
                        let why = facts
                            .not_judged
                            .iter()
                            .filter(|n| n.is_gap())
                            .map(|n| format!("{} · {}", n.check, n.text(&texts)))
                            .collect::<Vec<_>>()
                            .join("\n");
                        ui.colored_label(ink(noted()), tr("project-open")).on_hover_text(why);
                    }
                    Ok(facts) if facts.passed() => drop(ui.colored_label(ink(passing()), tr("project-met"))),
                    Ok(facts) => {
                        let tr = sim_machines::translations(model.lang, v.entry);
                        let why = sim_components::report::check_labels(&facts.failing().join(", "), false, &tr);
                        ui.colored_label(ink(over_limit()), tr.tr("project-not-met")).on_hover_text(why);
                    }
                }
            }
            ui.end_row();
            for (k, r) in project.requirements.iter().enumerate() {
                ui.weak(&r.name).on_hover_text(r.asked());
                for c in &opened.checked {
                    let held = &c.held[k];
                    let value = held.value.map_or("–".into(), |v| r.with_unit(v));
                    let value = format!("{} {}", sign(colour(held.ok)), numbers::shown(&value));
                    ui.colored_label(ink(colour(held.ok)), value).on_hover_text(tr(met_key(held.ok)));
                }
                ui.end_row();
            }
            ui.weak(tr("offer-price"));
            for c in &opened.checked {
                let priced = c.facts.as_ref().map(|f| project.priced(f)).unwrap_or_default();
                let sum = money(priced.sum, currency, model.lang);
                match (priced.sum > 0.0, priced.complete) {
                    (false, _) => ui.label("–"),
                    (true, true) => ui.label(sum),
                    (true, false) => ui.label(format!("{sum} ({})", tr("ui-project-incomplete"))),
                };
            }
            ui.end_row();
            ui.weak("");
            for (i, _) in project.variants.iter().enumerate() {
                ui.horizontal(|ui| {
                    if ui.small_button(tr("ui-project-open")).clicked() {
                        actions.push(Action::TakeOver(TakeOver::Variant(i)));
                    }
                    let run = opened.checked[i].facts.is_ok();
                    if ui.add_enabled(run, egui::Button::new(tr("ui-project-offer")).small()).clicked() {
                        actions.push(Action::Project(ProjectAction::Offer(i)));
                    }
                });
            }
            ui.end_row();
        });
    });
    if project.variants.len() > 1 {
        let base = &project.variants[0].name;
        egui::CollapsingHeader::new(format!("{} · {base}", tr("ui-project-differences"))).show(ui, |ui| match &opened
            .differences
        {
            Ok(all) => {
                for (v, diffs) in project.variants.iter().zip(all).skip(1) {
                    ui.collapsing(format!("{} → {} ({})", base, v.name, diffs.len()), |ui| {
                        for d in diffs {
                            ui.monospace(format!(
                                "{}   {} → {}",
                                d.key,
                                d.before.as_deref().unwrap_or("∅"),
                                d.after.as_deref().unwrap_or("∅")
                            ));
                        }
                    });
                }
            }
            Err(e) => {
                ui.colored_label(ink(noted()), e);
            }
        });
    }
    if !project.changes.is_empty() {
        ui.add_space(6.0);
        ui.strong(tr("ui-project-changes"));
        for change in project.changes.iter().rev() {
            ui.add(Label::new(format!("{}  {}", change.date, change.text)).wrap());
        }
    }
}
