//! The CAD tab: a STEP file made into a machine (`sim_app::cad`). Faces are picked in the 3D view, which shows the file in
//! place of the machine; here its solids are shared out among the links, and the joints get their limits.

use super::*;
use sim_app::cad::{CadAction, CadWork};
use sim_app::search_views::ViewJob;
use sim_components::step::Surface;
use sim_machines::cad_machine::{Joint, MATERIALS, Plan, Weight};

pub(super) fn tab(ui: &mut Ui, model: &Model, inputs: &mut Inputs, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    ui.strong(tr("ui-cad"));
    ui.add(Label::new(RichText::new(tr("ui-cad-hint")).color(dim())).wrap());
    ui.horizontal_wrapped(|ui| {
        let name = ui.label(tr("ui-cad-file"));
        ui.add(TextEdit::singleline(&mut inputs.cad_file).desired_width(200.0)).labelled_by(name.id);
        if ui.button(tr("ui-project-pick")).clicked() {
            actions.push(Action::Cad(CadAction::Pick));
        }
        if model.views.running(ViewJob::Cad) {
            ui.spinner();
        } else if ui.button(tr("ui-cad-read")).clicked() {
            actions.push(Action::RunView(ViewJob::Cad));
        }
    });
    let Some(work) = &model.views.cad else { return };
    if work.replacement.is_some() {
        ui.colored_label(ink(noted()), tr("ui-cad-changed"));
        ui.horizontal_wrapped(|ui| {
            for (key, accept) in [("ui-cad-keep", false), ("ui-cad-replace", true)] {
                if ui.button(tr(key)).clicked() {
                    actions.push(Action::Cad(CadAction::Replace(accept)));
                }
            }
        });
        return;
    }
    let mut plan = work.plan.clone();
    ui.horizontal_wrapped(|ui| {
        let mut shown = model.views.cad_shown;
        if ui.checkbox(&mut shown, tr("ui-cad-show")).changed() {
            actions.push(Action::Cad(CadAction::Show(shown)));
        }
        if ui.button(tr("ui-cad-close")).clicked() {
            actions.push(Action::Cad(CadAction::Close));
        }
    });
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("ui-cad-up"));
        for (i, axis) in ["X", "Y", "Z"].into_iter().enumerate() {
            ui.radio_value(&mut plan.up, i, axis);
        }
    });
    // Not among the parts left out, which are folded away: with another unit every figure below is wrong.
    if let Some((key, what)) = work.model.skipped.iter().find(|(key, _)| *key == "step-no-unit") {
        ui.colored_label(ink(noted()), format!("{}: {what}", tr(key)));
    }
    if !work.model.skipped.is_empty() {
        egui::CollapsingHeader::new(format!("{} ({})", tr("ui-cad-skipped"), work.model.skipped.len())).show(
            ui,
            |ui| {
                for (key, what) in work.model.skipped.iter().take(100) {
                    ui.colored_label(ink(noted()), format!("{}: {what}", tr(key)));
                }
            },
        );
    }
    ui.separator();
    if !work.connections.edges.is_empty() || work.connections.truncated {
        use sim_machines::cad_machine::mates::Kind;
        egui::CollapsingHeader::new(format!("{} ({})", tr("ui-cad-connections"), work.connections.edges.len())).show(
            ui,
            |ui| {
                ui.weak(tr("ui-cad-connections-hint"));
                if work.connections.truncated {
                    ui.colored_label(ink(noted()), tr("ui-cad-mates-limit"));
                }
                egui::ScrollArea::vertical().id_salt("connections").max_height(210.).show(ui, |ui| {
                    for e in &work.connections.edges {
                        ui.horizontal_wrapped(|ui| {
                            let group = work.connections.component[e.solids[0]];
                            let label = tr(match e.kind {
                                Kind::Coaxial => "ui-cad-coaxial",
                                Kind::Plane => "ui-cad-plane-pair",
                                Kind::Shoulder => "ui-cad-shoulder",
                                Kind::Interference => "ui-cad-interference",
                            });
                            ui.label(format!("#{group} · {label} (×{})", e.evidence));
                            for pair in [e.cylinders, e.planes].into_iter().flatten() {
                                for (s, f) in e.solids.into_iter().zip(pair) {
                                    let solid = &work.model.solids[s];
                                    if ui
                                        .selectable_label(
                                            work.picked == Some((s, f)),
                                            format!("{} [{s}/{f}]", solid.name),
                                        )
                                        .on_hover_text(solid.path.join("/"))
                                        .clicked()
                                    {
                                        actions.push(Action::Cad(CadAction::Inspect(s, f)));
                                    }
                                }
                            }
                        });
                    }
                });
            },
        );
    }
    if !work.matches.pairs.is_empty() || work.matches.truncated {
        egui::CollapsingHeader::new(format!("{} ({})", tr("ui-cad-mates"), work.matches.pairs.len())).show(ui, |ui| {
            ui.weak(tr("ui-cad-mates-hint"));
            if work.matches.truncated {
                ui.colored_label(ink(noted()), tr("ui-cad-mates-limit"));
            }
            egui::ScrollArea::vertical().max_height(210.).show(ui, |ui| {
                for m in &work.matches.pairs {
                    ui.horizontal_wrapped(|ui| {
                        for (s, f) in [m.shaft, m.bore] {
                            let solid = &work.model.solids[s];
                            let button =
                                ui.selectable_label(work.picked == Some((s, f)), format!("{} [{s}/{f}]", solid.name));
                            if button.on_hover_text(solid.path.join("/")).clicked() {
                                actions.push(Action::Cad(CadAction::Inspect(s, f)));
                            }
                        }
                        let clearance =
                            model.tr.tr_arg("ui-cad-mates-clearance", &format!("{:+.1}", m.radial_clearance * 1e6));
                        let overlap = model.tr.tr_arg("ui-cad-mates-overlap", &format!("{:.2}", m.overlap * 1e3));
                        ui.monospace(format!("{clearance} · {overlap}"));
                    });
                }
            });
        });
    }
    picked(ui, model, work, &mut plan, actions);
    ui.separator();
    joints(ui, model, work, &mut plan, actions);
    ui.separator();
    solids(ui, model, work, &mut plan);
    ui.separator();
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("ui-cad-tool"));
        match plan.tool {
            Some(at) => ui.label(format!("{} m", at.map(number).join(", "))),
            None => ui.weak(tr("ui-cad-tool-none")),
        };
    });
    // What still keeps the machine from being made, said before the button is pressed.
    let refused = plan.chain(&work.model).err();
    ui.horizontal_wrapped(|ui| {
        let building = model.views.cad_build.is_some();
        if ui.add_enabled(refused.is_none() && !building, egui::Button::new(tr("ui-cad-build"))).clicked() {
            actions.push(Action::Cad(CadAction::Build));
        }
        if building {
            ui.spinner();
        }
        if ui.button(tr("ui-cad-plan-save")).on_hover_text(tr("ui-cad-plan-hint")).clicked() {
            actions.push(Action::Cad(CadAction::SavePlan));
        }
        if ui.button(tr("ui-cad-plan-load")).clicked() {
            actions.push(Action::Cad(CadAction::LoadPlan));
        }
    });
    if let Some(e) = refused {
        ui.colored_label(ink(noted()), format!("{}: {}", tr("ui-cad-missing"), model.tr.tr_arg(e.key(), e.detail())));
    }
    if plan != work.plan {
        actions.push(Action::Cad(CadAction::Plan(plan)));
    }
}

/// The face clicked last: what it can become, and where its solid belongs.
fn picked(ui: &mut Ui, model: &Model, work: &CadWork, plan: &mut Plan, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let Some((s, f)) = work.picked else {
        ui.weak(tr("ui-cad-pick"));
        return;
    };
    let solid = &work.model.solids[s];
    let kind = match solid.faces[f].surface {
        Surface::Plane { .. } => tr("ui-cad-plane"),
        Surface::Cylinder { radius, .. } => {
            numbers::shown(&format!("{} {:.2} mm", tr("ui-cad-cylinder"), 2e3 * radius))
        }
        Surface::Cone { .. } => tr("ui-cad-cone"),
        Surface::Torus { .. } => tr("ui-cad-torus"),
        Surface::Sphere { .. } | Surface::Other => tr("ui-cad-freeform"),
    };
    ui.add(Label::new(format!("{}: {kind}", solid.name)).wrap());
    ui.horizontal_wrapped(|ui| {
        let joint = work.picked_joint();
        let key = if joint.as_ref().is_some_and(|j| j.slides) { "ui-cad-add-slide" } else { "ui-cad-add-turn" };
        if ui.add_enabled(joint.is_some(), egui::Button::new(tr(key))).clicked() {
            actions.push(Action::Cad(CadAction::AddJoint));
        }
        if ui.button(tr("ui-cad-tool-here")).clicked() {
            actions.push(Action::Cad(CadAction::Tool));
        }
    });
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("ui-cad-belongs"));
        owner(ui, model, work, plan, s, "picked");
    });
}

fn joints(ui: &mut Ui, model: &Model, work: &CadWork, plan: &mut Plan, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    ui.strong(tr("ui-cad-joints"));
    if plan.joints.is_empty() {
        ui.weak(tr("ui-cad-joints-none"));
    }
    let mut at = work.at.clone();
    for (k, joint) in plan.joints.iter_mut().enumerate() {
        ui.push_id(("cad-joint", k), |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.colored_label(ink(colours()[k % colours().len()]), format!("{}", k + 1));
                ui.add(TextEdit::singleline(&mut joint.name).desired_width(100.0));
                ui.label(tr(if joint.slides { "ui-cad-slides" } else { "ui-cad-turns" }));
                if ui.small_button(tr("ui-cad-flip")).on_hover_text(tr("ui-cad-flip-hint")).clicked() {
                    joint.axis = joint.axis.map(|a| -a);
                }
                if ui.small_button(tr("ui-cad-remove")).clicked() {
                    actions.push(Action::Cad(CadAction::RemoveJoint(k)));
                }
            });
            ui.horizontal_wrapped(|ui| limits(ui, model, joint, at.get_mut(k)));
        });
    }
    if at != work.at {
        actions.push(Action::Cad(CadAction::Move(at)));
    }
}

/// The joint's ends in degrees or millimetres, and a slider that moves what it carries in the view.
fn limits(ui: &mut Ui, model: &Model, joint: &mut Joint, at: Option<&mut f64>) {
    let (scale, unit) = if joint.slides { (1e3, " mm") } else { (1f64.to_degrees(), "°") };
    ui.label(model.tr.tr("ui-cad-limits"));
    for end in &mut joint.limits {
        let mut shown = *end * scale;
        if ui.add(drag(&mut shown).speed(1.0).suffix(unit).max_decimals(2)).changed() {
            *end = shown / scale;
        }
    }
    let Some(at) = at else { return };
    let mut shown = *at * scale;
    let [low, high] = joint.limits.map(|l| l * scale);
    if low < high && ui.add(slide(&mut shown, low..=high).suffix(unit).max_decimals(1)).changed() {
        *at = shown / scale;
    }
}

fn solids(ui: &mut Ui, model: &Model, work: &CadWork, plan: &mut Plan) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let all = &work.model.solids;
    let free = all.len() - plan.parts.len();
    ui.strong(format!("{} ({}, {}: {free})", tr("ui-cad-solids"), all.len(), tr("ui-cad-unassigned")));
    if free > 0 && ui.button(tr("ui-cad-rest-to-base")).clicked() {
        for (s, solid) in all.iter().enumerate().filter(|(s, _)| work.link_of(*s).is_none()) {
            CadWork::assign(plan, s, solid, Some((0, Weight::Density(MATERIALS[0].1))));
        }
    }
    // An assembly may have thousands: only the rows in sight are laid out.
    let height = ui.spacing().interact_size.y;
    ScrollArea::both().id_salt("cad-solids").max_height(260.0).show_rows(ui, height, all.len(), |ui, rows| {
        for s in rows {
            ui.horizontal(|ui| {
                owner(ui, model, work, plan, s, "row");
                let name = RichText::new(&all[s].name);
                let marked = work.picked.is_some_and(|p| p.0 == s);
                let label = ui.label(if marked { name.strong() } else { name }).on_hover_text(all[s].path.join(" / "));
                if !all[s].closed {
                    label.on_hover_text(tr("ui-cad-open"));
                    ui.colored_label(ink(noted()), "!").on_hover_text(tr("ui-cad-open"));
                }
            });
        }
    });
}

/// Which link a solid belongs to and what it weighs.
fn owner(ui: &mut Ui, model: &Model, work: &CadWork, plan: &mut Plan, s: usize, salt: &str) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let solid = &work.model.solids[s];
    let now = plan.parts.iter().find(|p| p.solid == s).map(|p| (p.link, p.weight));
    let named = |plan: &Plan, link: Option<usize>| match link {
        None => tr("ui-cad-nowhere"),
        Some(0) => tr("ui-cad-base"),
        Some(k) => plan.joints.get(k - 1).map_or(String::new(), |j| format!("{k} {}", j.name)),
    };
    // A solid with gaps in its surface has no volume to multiply a density with.
    let usual = if solid.closed { Weight::Density(MATERIALS[0].1) } else { Weight::Mass(1.0) };
    let mut to = now;
    ComboBox::from_id_salt(("cad-link", salt, s)).width(110.0).selected_text(named(plan, now.map(|n| n.0))).show_ui(
        ui,
        |ui| {
            for link in std::iter::once(None).chain((0..=plan.joints.len()).map(Some)) {
                if ui.selectable_label(link == now.map(|n| n.0), named(plan, link)).clicked() {
                    to = link.map(|k| (k, now.map_or(usual, |n| n.1)));
                }
            }
        },
    );
    if let Some((link, weight)) = now.filter(|n| n.0 > 0) {
        let material = |d: f64| MATERIALS.iter().find(|m| m.1 == d).map(|m| tr(m.0));
        let text = match weight {
            Weight::Density(d) => material(d).unwrap_or_else(|| format!("{d} kg/m³")),
            Weight::Mass(_) => tr("ui-cad-mass"),
        };
        ComboBox::from_id_salt(("cad-weight", salt, s)).width(90.0).selected_text(text).show_ui(ui, |ui| {
            for (key, density) in MATERIALS.iter().filter(|_| solid.closed) {
                if ui.selectable_label(weight == Weight::Density(*density), tr(key)).clicked() {
                    to = Some((link, Weight::Density(*density)));
                }
            }
            if ui.selectable_label(matches!(weight, Weight::Mass(_)), tr("ui-cad-mass")).clicked() {
                // From what it weighs so far, so that the number typed over is a likely one.
                let mass = match weight {
                    Weight::Density(d) => d * solid.volume,
                    Weight::Mass(m) => m,
                };
                to = Some((link, Weight::Mass(mass)));
            }
        });
        match weight {
            Weight::Density(d) => drop(ui.weak(numbers::shown(&format!("{:.3} kg", d * solid.volume)))),
            Weight::Mass(mut m) => {
                let field = drag(&mut m).speed(0.01).range(1e-6..=1e6).max_decimals(4).suffix(" kg");
                if ui.add(field).changed() {
                    to = Some((link, Weight::Mass(m)));
                }
            }
        }
    }
    if to != now {
        CadWork::assign(plan, s, solid, to);
    }
}
