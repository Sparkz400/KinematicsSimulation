//! The schematic: the machine file's nodes as boxes on a canvas to drag and to zoom, what they name as lines between
//! them, and the values of the one picked beside it. Everything about a kind of node comes from the netlist's own list
//! of nodes (`sim_app::schematic`).

use super::*;
use egui::{Pos2, WidgetInfo, WidgetType, pos2};
use sim_app::model::{AXES, Draw, Drawing};
use sim_app::schematic::{self, Node};
use sim_netlist::netlist::Kind;

const BOX: egui::Vec2 = vec2(136.0, 40.0);

/// A label key's words for a node's kind, and for a field: its own ("node-field-…") or the parameter's of that name.
fn field_name(model: &Model, field: &str) -> String {
    let own = format!("node-field-{field}");
    let key = if model.tr.has(&own) { own } else { format!("param-{field}") };
    model.tr.tr(&key).to_string()
}

/// The window over the 3D `view` while the model has a drawing.
pub fn window(ctx: &egui::Context, model: &Model, view: Rect, actions: &mut Vec<Action>) {
    let Some(drawing) = &model.drawing else { return };
    let tr = |key: &str| model.tr.tr(key).to_string();
    let mut open = true;
    if !drawing.canvas {
        egui::Window::new(tr("schematic-build-title"))
            .id("build".into())
            .open(&mut open)
            .default_width(430.0)
            .resizable(false)
            // In the view's lower corner, off the machine in its middle.
            .pivot(egui::Align2::RIGHT_BOTTOM)
            .default_pos(view.right_bottom() - vec2(10.0, 70.0))
            .show(ctx, |ui| {
                bar(ui, model, drawing, actions);
                said(ui, model, drawing);
                let picked = drawing.selected.as_ref().map(|id| model.tr.tr_arg("schematic-build-picked", id));
                ui.label(picked.unwrap_or_else(|| tr("schematic-build-hint")));
            });
        if !open {
            actions.push(Action::Draw(Draw::Close));
        }
        return;
    }
    let screen = ctx.content_rect();
    egui::Window::new(tr("schematic-title"))
        .id("schematic".into())
        .open(&mut open)
        .default_size(vec2(0.62 * screen.width(), 0.66 * screen.height()))
        .default_pos(screen.min + vec2(0.19 * screen.width(), 0.1 * screen.height()))
        .show(ctx, |ui| {
            bar(ui, model, drawing, actions);
            said(ui, model, drawing);
            ui.separator();
            let height = ui.available_height().max(260.0);
            ui.horizontal_top(|ui| {
                let side = 300.0;
                let canvas_size = vec2((ui.available_width() - side - 12.0).max(200.0), height);
                ui.allocate_ui(canvas_size, |ui| {
                    ui.set_min_size(canvas_size);
                    canvas(ui, model, drawing, actions);
                });
                ui.separator();
                ScrollArea::vertical().id_salt("schematic-values").max_height(height).show(ui, |ui| {
                    ui.set_width(side - 16.0);
                    ui.vertical(|ui| values(ui, model, drawing, actions));
                });
            });
        });
    if !open {
        actions.push(Action::Draw(Draw::Close));
    }
}

fn bar(ui: &mut Ui, model: &Model, d: &Drawing, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    ui.horizontal_wrapped(|ui| {
        if ui.add_enabled(d.can_undo(), egui::Button::new(tr("schematic-undo"))).clicked() {
            actions.push(Action::Draw(Draw::Undo));
        }
        if ui.add_enabled(d.can_redo(), egui::Button::new(tr("schematic-redo"))).clicked() {
            actions.push(Action::Draw(Draw::Redo));
        }
        let other = if d.canvas { "schematic-in-view" } else { "schematic-as-boxes" };
        if ui.button(tr(other)).clicked() {
            actions.push(Action::Draw(Draw::Open(!d.canvas)));
        }
        ui.menu_button(tr("schematic-add-axis"), |ui| {
            ui.set_width(300.0);
            // On the body picked, else on the last one: an axis more goes on top.
            let bodies: Vec<&Node> = d.nodes.iter().filter(|n| n.list == "body").collect();
            let picked = d.selected.clone().filter(|id| bodies.iter().any(|b| b.id == *id));
            // Another body picked is the carrier in place of the one chosen here before.
            let kept = ui.id().with(("carrier", &picked));
            let mut carrier: Option<String> = ui
                .data_mut(|m| m.get_temp(kept))
                .unwrap_or_else(|| picked.or_else(|| bodies.last().map(|b| b.id.clone())));
            carrier = carrier.filter(|id| bodies.iter().any(|b| b.id == *id));
            ui.label(tr("schematic-carrier"));
            let shown = carrier.clone().unwrap_or_else(|| tr("schematic-frame"));
            ComboBox::from_id_salt("schematic-carrier").selected_text(shown).show_ui(ui, |ui| {
                ui.selectable_value(&mut carrier, None, tr("schematic-frame"));
                for b in &bodies {
                    ui.selectable_value(&mut carrier, Some(b.id.clone()), &b.id);
                }
            });
            ui.data_mut(|m| m.insert_temp(kept, carrier.clone()));
            for (key, text, axis) in AXES {
                ui.horizontal(|ui| {
                    ui.label(tr(key));
                    let turning = key == "schematic-axis-turning";
                    for (upright, key) in [(false, "schematic-level"), (true, "schematic-upright")] {
                        let name = if turning { "schematic-put-on" } else { key };
                        if !(turning && upright) && ui.button(tr(name)).clicked() {
                            match schematic::assembly(text, axis) {
                                Ok(part) => {
                                    actions.push(Action::Draw(Draw::Insert(part, carrier.clone(), upright)));
                                }
                                Err(e) => debug_assert!(false, "{e:?}"),
                            }
                            ui.close();
                        }
                    }
                });
            }
            ui.separator();
            ui.horizontal(|ui| {
                ui.label(tr("schematic-axis-saved"));
                for (upright, key) in [(false, "schematic-level"), (true, "schematic-upright")] {
                    if ui.button(tr(key)).clicked() {
                        actions.push(Action::OpenAssembly(carrier.clone(), upright));
                        ui.close();
                    }
                }
            });
        });
        ui.menu_button(tr("schematic-add"), |ui| {
            for list in schematic::offered(&d.nodes) {
                if ui.button(tr(&format!("node-{list}"))).clicked() {
                    actions.push(Action::Draw(Draw::Add(list)));
                    ui.close();
                }
            }
        });
        let picked = d.selected.as_ref().and_then(|id| d.nodes.iter().find(|n| n.id == *id));
        if ui.add_enabled(picked.is_some(), egui::Button::new(tr("schematic-remove"))).clicked()
            && let Some(n) = picked
        {
            actions.push(Action::Draw(Draw::Remove(vec![n.id.clone()])));
        }
        // A body stands for the axis that carries it last.
        let axis = picked.and_then(|n| match n.list {
            "axis" => Some(n.id.clone()),
            "body" => n.names().into_iter().filter(|(field, _)| *field == "axes").map(|(_, axis)| axis).next_back(),
            _ => None,
        });
        if let Some(axis) = axis {
            if ui.button(tr("schematic-remove-axis")).on_hover_text(tr("schematic-remove-axis-hint")).clicked() {
                actions.push(Action::Draw(Draw::RemoveAxis(axis.clone())));
            }
            if ui.button(tr("schematic-save-axis")).on_hover_text(tr("schematic-save-axis-hint")).clicked() {
                actions.push(Action::SaveAssembly(axis));
            }
        }
    });
}

/// Whether what is drawn is the machine shown, else what it lacks, the parser's reason first.
fn said(ui: &mut Ui, model: &Model, d: &Drawing) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let Some((node, (key, what))) = &d.refused else {
        ui.colored_label(passing(), tr("schematic-whole"));
        return;
    };
    ui.colored_label(ink(over_limit()), tr("schematic-not-yet"));
    let line = |key: &str, what: &str| {
        let text = tr(key);
        if text.contains(what) || what.is_empty() { text } else { format!("{text}: {what}") }
    };
    for (id, (key, what)) in d.lacks.iter().take(4) {
        ui.label(format!("{id}: {}", model.tr.tr_arg(key, what)));
    }
    if d.lacks.is_empty() {
        ui.label(format!("{}{}", node.as_ref().map_or(String::new(), |n| format!("{n}: ")), line(key, what)));
    }
}

/// A node's name on its box: its id, and its kind under it.
fn canvas(ui: &mut Ui, model: &Model, d: &Drawing, actions: &mut Vec<Action>) {
    let kept = ui.id().with("schematic-view");
    let places: Vec<Pos2> = schematic::places(&d.nodes).iter().map(|p| pos2(p[0], p[1])).collect();
    let all = places.iter().fold(Rect::NOTHING, |all, p| all.union(Rect::from_min_size(*p, BOX))).expand(24.0);
    let mut view: Rect = ui.data(|m| m.get_temp(kept)).unwrap_or(all);
    // Where a box being dragged is, before the drag ends and the file takes it.
    let dragged = ui.id().with("schematic-drag");
    let held: Option<(String, Pos2)> = ui.data(|m| m.get_temp(dragged));
    let place = |k: usize| match &held {
        Some((id, at)) if *id == d.nodes[k].id => *at,
        _ => places[k],
    };
    ui.painter().rect_filled(ui.available_rect_before_wrap(), 3.0, inset());
    let wrong = |id: &str| {
        d.lacks.iter().any(|(n, _)| n == id) || d.refused.as_ref().is_some_and(|(n, _)| n.as_deref() == Some(id))
    };
    let shown = egui::Scene::new().zoom_range(0.2..=2.0).show(ui, &mut view, |ui| {
        ui.set_min_size(all.size());
        let painter = ui.painter().clone();
        let side = |k: usize, right: bool| place(k) + vec2(if right { BOX.x } else { 0.0 }, 0.5 * BOX.y);
        for (k, n) in d.nodes.iter().enumerate() {
            for (field, id) in n.names() {
                let Some(to) = d.nodes.iter().position(|o| o.id == id) else { continue };
                let lit = d.selected.as_deref().is_some_and(|s| s == n.id || s == id);
                let color = if lit { chalk() } else { machined() };
                let right = place(to).x > place(k).x;
                let (a, b) = (side(k, right), side(to, !right));
                let bend = vec2(0.5 * (b.x - a.x).abs().max(30.0) * if right { 1.0 } else { -1.0 }, 0.0);
                let curve = [a, a + bend, b - bend, b];
                let stroke = Stroke::new(if lit { 2.0 } else { 1.0 }, color);
                painter.add(egui::epaint::CubicBezierShape::from_points_stroke(
                    curve,
                    false,
                    Color32::TRANSPARENT,
                    stroke,
                ));
                if lit && d.selected.as_deref() == Some(n.id.as_str()) {
                    let font = FontId::proportional(10.0);
                    let at = a + 0.5 * (b - a);
                    painter.text(at, egui::Align2::CENTER_BOTTOM, field_name(model, field), font, dim());
                }
            }
        }
        // An arm's joints, one on the other.
        let joints: Vec<usize> = (0..d.nodes.len()).filter(|&k| d.nodes[k].list == "joint").collect();
        for pair in joints.windows(2) {
            painter.line_segment([side(pair[0], true), side(pair[1], false)], Stroke::new(1.5, dim()));
        }
        for (k, n) in d.nodes.iter().enumerate() {
            let rect = Rect::from_min_size(place(k), BOX);
            let response = ui.interact(rect, ui.id().with(("node", &n.id)), Sense::click_and_drag());
            let kind = model.tr.tr(&format!("node-{}", n.list)).to_string();
            let name = format!("{} {kind}", n.id);
            response.widget_info(|| WidgetInfo::labeled(WidgetType::Button, true, name.clone()));
            let picked = d.selected.as_deref() == Some(n.id.as_str());
            let edge = if wrong(&n.id) {
                Stroke::new(2.0, ink(over_limit()))
            } else {
                Stroke::new(if picked { 2.0 } else { 1.0 }, if picked { chalk() } else { dim() })
            };
            painter.rect(rect, 5.0, graphite(), edge, egui::StrokeKind::Inside);
            let text = |offset: f32, words: &str, size: f32, color: Color32| {
                let clip = painter.with_clip_rect(rect.shrink(3.0));
                let at = rect.min + vec2(8.0, offset);
                clip.text(at, egui::Align2::LEFT_TOP, words, FontId::proportional(size), color);
            };
            text(5.0, &n.id, 13.0, chalk());
            text(22.0, &kind, 10.5, dim());
            if response.clicked() {
                actions.push(Action::Draw(Draw::Select(Some(n.id.clone()))));
            }
            if response.dragged() {
                let at = place(k) + response.drag_delta();
                ui.data_mut(|m| m.insert_temp(dragged, (n.id.clone(), at)));
            }
            if response.drag_stopped() {
                let at = place(k);
                ui.data_mut(|m| m.remove::<(String, Pos2)>(dragged));
                actions.push(Action::Draw(Draw::Move(n.id.clone(), [at.x, at.y])));
            }
        }
    });
    if shown.response.clicked() {
        actions.push(Action::Draw(Draw::Select(None)));
    }
    ui.data_mut(|m| m.insert_temp(kept, view));
}

/// A field that gives its text when the user is done with it (Enter, Tab or a click elsewhere), and only if it changed.
fn typed(ui: &mut Ui, id: egui::Id, now: &str, label: &str, width: f32) -> Option<String> {
    let mut text: String = ui.data(|m| m.get_temp(id)).unwrap_or_else(|| now.to_string());
    let response = ui.add(TextEdit::singleline(&mut text).desired_width(width));
    response.widget_info(|| {
        let mut info = WidgetInfo::text_edit(true, now, &text, "");
        info.label = Some(label.to_string());
        info
    });
    if response.has_focus() || response.changed() {
        ui.data_mut(|m| m.insert_temp(id, text.clone()));
    }
    if response.lost_focus() {
        ui.data_mut(|m| m.remove::<String>(id));
        return (text != now).then_some(text);
    }
    None
}

/// What was typed for a number: the number, or the path of one in quotes. `None` for what is neither, which is told
/// (`numbers::refused`).
fn number(text: &str) -> Option<String> {
    let text = text.trim();
    if text.starts_with(|c: char| c.is_alphabetic() || c == '_') {
        return Some(Value::from(text).to_string());
    }
    numbers::parse(text).map(|v| format!("{v:?}"))
}

/// A number as a field shows it: itself, or the path it names.
fn bare(value: &Value) -> String {
    value.as_str().map_or_else(|| numbers::shown(&value.to_string()), str::to_string)
}

fn values(ui: &mut Ui, model: &Model, d: &Drawing, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let Some(n) = d.selected.as_ref().and_then(|id| d.nodes.iter().find(|n| n.id == *id)) else {
        ui.weak(tr("schematic-pick"));
        return;
    };
    ui.strong(tr(&format!("node-{}", n.list)));
    for (_, (key, what)) in d.lacks.iter().filter(|(id, _)| *id == n.id) {
        ui.colored_label(ink(over_limit()), model.tr.tr_arg(key, what));
    }
    let ids = |lists: &[&str]| -> Vec<String> {
        d.nodes.iter().filter(|o| lists.contains(&o.list) && o.id != n.id).map(|o| o.id.clone()).collect()
    };
    let config: toml::Table = d.text.parse().unwrap_or_default();
    let remove = |what: &str| model.tr.tr_arg("ui-schematic-remove-value", what);
    for f in schematic::fields(n.list) {
        let now = n.values.get(f.name);
        let label = field_name(model, f.name);
        let mut set = |value: Option<String>| actions.push(Action::Draw(Draw::Field(n.id.clone(), f.name, value)));
        let id = ui.id().with((&n.id, f.name));
        // What a field may be left out of, and is, takes one line; what is given takes its own.
        let head =
            |ui: &mut Ui| ui.label(if f.required { label.clone() } else { format!("{label} ·") }).on_hover_text(f.doc);
        match f.kind {
            Kind::Position => {}
            Kind::Id => {
                head(ui);
                if let Some(new) = typed(ui, id, &n.id, &label, 200.0) {
                    actions.push(Action::Draw(Draw::Rename(n.id.clone(), new.trim().to_string())));
                }
            }
            Kind::Key | Kind::Table => {
                head(ui);
                let text = now.map(bare).unwrap_or_default();
                if let Some(new) = typed(ui, id, &text, &label, 200.0) {
                    let new = new.trim();
                    set((!new.is_empty()).then(|| Value::from(new).to_string()));
                }
            }
            Kind::Number => {
                head(ui);
                let text = now.map(bare).unwrap_or_default();
                let path = now.and_then(Value::as_str);
                ui.horizontal(|ui| {
                    // The number itself, where the field names one of the config: changed there.
                    let meant = path.and_then(|p| schematic::number_at(&config, p));
                    if let (Some(path), Some(meant)) = (path, meant)
                        && let Some(new) =
                            typed(ui, id.with("number"), &numbers::shown(&meant.to_string()), &label, 80.0)
                        && let Some(new) = number(&new)
                    {
                        actions.push(Action::Draw(Draw::Path(path.to_string(), new)));
                    }
                    let name =
                        if path.is_some() { format!("{label} ({})", tr("schematic-path")) } else { label.clone() };
                    if let Some(new) = typed(ui, id, &text, &name, if path.is_some() { 180.0 } else { 80.0 }) {
                        let value = number(&new);
                        if value.is_some() || new.trim().is_empty() {
                            actions.push(Action::Draw(Draw::Field(n.id.clone(), f.name, value)));
                        }
                    }
                });
            }
            Kind::Bool => {
                let mut on = now.and_then(Value::as_bool).unwrap_or(false);
                if ui.checkbox(&mut on, &label).on_hover_text(f.doc).changed() {
                    set(on.then(|| "true".to_string()));
                }
            }
            Kind::Choice(words) => {
                head(ui);
                let now = now.and_then(Value::as_str).unwrap_or_default();
                pick(ui, id, now, words.iter().map(|w| w.to_string()), !f.required, &mut set);
            }
            Kind::Ref(target) => {
                head(ui);
                let now = now.and_then(Value::as_str).unwrap_or_default();
                pick(ui, id, now, ids(&[target]).into_iter(), !f.required, &mut set);
            }
            Kind::Refs(_) | Kind::Route(_) => {
                head(ui);
                let targets: &[&str] = match f.kind {
                    Kind::Refs(ref target) => std::slice::from_ref(target),
                    Kind::Route(lists) => lists,
                    _ => &[],
                };
                let now: Vec<String> = now
                    .and_then(Value::as_array)
                    .into_iter()
                    .flatten()
                    .filter_map(Value::as_str)
                    .map(String::from)
                    .collect();
                let write = |ids: Vec<String>| {
                    let list = Value::Array(ids.into_iter().map(Value::from).collect()).to_string();
                    (f.required || list != "[]").then_some(list)
                };
                ui.horizontal_wrapped(|ui| {
                    for (k, id) in now.iter().enumerate() {
                        if ui.small_button(format!("{id} ×")).clicked() {
                            let mut left = now.clone();
                            left.remove(k);
                            set(write(left));
                        }
                    }
                    let free = ids(targets).into_iter().filter(|id| !now.contains(id));
                    let mut more = |value: Option<String>| {
                        let id = value.and_then(|v| v.parse::<Value>().ok()).and_then(|v| v.as_str().map(String::from));
                        set(write(now.iter().cloned().chain(id).collect()));
                    };
                    pick(ui, id, "+", free, false, &mut more);
                });
            }
            Kind::Coefficients(target) => {
                head(ui);
                let now = now.and_then(Value::as_table).cloned().unwrap_or_default();
                let write = |t: toml::Table| (f.required || !t.is_empty()).then(|| Value::Table(t).to_string());
                for (to, c) in &now {
                    ui.horizontal(|ui| {
                        ui.label(to);
                        if let Some(new) = typed(ui, id.with(to), &bare(c), &format!("{label} {to}"), 70.0)
                            && let Some(new) = number(&new)
                        {
                            let mut t = now.clone();
                            t.insert(to.clone(), new.parse().unwrap_or(Value::Float(0.0)));
                            set(write(t));
                        }
                        if named(ui.small_button("×"), &remove(to)).clicked() {
                            let mut t = now.clone();
                            t.remove(to);
                            set(write(t));
                        }
                    });
                }
                let free = ids(&[target]).into_iter().filter(|id| !now.contains_key(id));
                let mut more = |value: Option<String>| {
                    if let Some(Value::String(to)) = value.and_then(|v| v.parse::<Value>().ok()) {
                        let mut t = now.clone();
                        t.insert(to, Value::Integer(1));
                        set(write(t));
                    }
                };
                pick(ui, id, "+", free, false, &mut more);
            }
            Kind::Point => {
                head(ui);
                let three = now.and_then(Value::as_array).cloned();
                let zero = || vec![Value::Float(0.0); 3];
                ui.horizontal(|ui| {
                    for k in 0..3 {
                        let text = three.as_ref().and_then(|t| t.get(k)).map(bare).unwrap_or_default();
                        let axis = ["x", "y", "z"][k];
                        if let Some(new) = typed(ui, id.with(k), &text, &format!("{label} {axis}"), 62.0)
                            && let Some(new) = number(&new)
                        {
                            let mut t = three.clone().unwrap_or_else(zero);
                            t[k] = new.parse().unwrap_or(Value::Float(0.0));
                            set(Some(Value::Array(t).to_string()));
                        }
                    }
                    if three.is_some() && !f.required && named(ui.small_button("×"), &remove(&label)).clicked() {
                        set(None);
                    }
                });
            }
        }
    }
    // A joint's motor has its number.
    let joint = d.nodes.iter().filter(|o| o.list == "joint").position(|o| o.id == n.id);
    match joint {
        Some(k) => parts(ui, model, &config, &(k + 1).to_string(), actions),
        None if n.list == "motor" => parts(ui, model, &config, &n.id, actions),
        None => {}
    }
}

/// The articles of a motor's own, from the catalogue: what it names in `[parts.<motor>]`, else what all name.
fn parts(ui: &mut Ui, model: &Model, config: &toml::Table, motor: &str, actions: &mut Vec<Action>) {
    use sim_components::catalog;
    let tr = |key: &str| model.tr.tr(key).to_string();
    let named = |key: &str| {
        let parts = config.get("parts")?;
        let own = parts.get(motor).and_then(|p| p.get(key)).or(parts.get(key))?;
        own.as_str().map(str::to_string)
    };
    ui.separator();
    ui.strong(tr("ui-new-parts"));
    let supply = named("motor_supply").unwrap_or_default();
    // The elements a motor can have of its own, where it has a place for them.
    let config = catalog::motor_config(&model.config, motor).ok();
    let place = |kind: &str| config.as_ref().is_some_and(|c| catalog::has_place(c, kind));
    let shown = [
        ("motor", "ui-parts-motor"),
        ("gearbox", "ui-search-gearbox"),
        ("drive", "ui-parts-drive"),
        ("coupling", "ui-parts-coupling"),
        ("brake", "ui-parts-brake"),
    ];
    for (key, label) in shown {
        if ["coupling", "brake"].contains(&key) && !place(key) && named(key).is_none() {
            continue;
        }
        ui.label(tr(label));
        let now = named(key).unwrap_or_default();
        let mut article = now.clone();
        ui.horizontal(|ui| {
            let id = ui.id().with(("part", motor, key));
            if let Some(new) = typed(ui, id, &now, &tr(label), 160.0) {
                article = new.trim().to_string();
            }
            catalogue_list(ui, model, key, &mut article, || match key {
                "motor" => {
                    let articles = config.as_ref().map(|c| catalog::articles_for(c, &supply));
                    articles.unwrap_or_default().into_iter().map(String::from).collect()
                }
                "gearbox" => catalog::gearboxes_for_motor(&named("motor").unwrap_or_default(), ""),
                "coupling" | "brake" => catalog::element_names(key).into_iter().map(String::from).collect(),
                _ => catalog::drives_for(&supply).into_iter().map(|(name, ..)| name.to_string()).collect(),
            });
        });
        if article != now {
            actions.push(Action::Draw(Draw::Part(motor.to_string(), key, article)));
        }
    }
}

/// One of `from`, or none where that may be: `set` gets it as TOML text.
fn pick(
    ui: &mut Ui,
    id: egui::Id,
    now: &str,
    from: impl Iterator<Item = String>,
    none: bool,
    set: &mut dyn FnMut(Option<String>),
) {
    ComboBox::from_id_salt(id).selected_text(now).width(120.0).show_ui(ui, |ui| {
        if none && ui.selectable_label(now.is_empty(), "–").clicked() {
            set(None);
        }
        for id in from {
            if ui.selectable_label(now == id, &id).clicked() && now != id {
                set(Some(Value::from(id).to_string()));
            }
        }
    });
}
