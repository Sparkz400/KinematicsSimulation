//! The cycle as a bar per segment over the replay bar: as long as it takes, the one under way with a pointer that runs
//! along. A click opens a segment's values under the bars, a drag puts it in another place. Every edit is one of the
//! config's `cycle.segment` (`Model::write_segments`), so that undo and Save have it.

use super::*;
use egui::{Align2, WidgetType, pos2};
use sim_app::simple::number as number_of;
use sim_core::Machine;

/// The narrowest a bar gets, so that a short segment can still be clicked.
const NARROWEST: f32 = 22.0;
const HEIGHT: f32 = 22.0;

pub fn bars(ui: &mut Ui, model: &Model, panels: PanelState, live: bool, width: f32, actions: &mut Vec<Action>) {
    let Some(segments) = model.cycle_segments() else { return };
    let tr = |key: &str| model.tr.tr(key).to_string();
    let carries = |s: &Value| s.get("payload").and_then(Value::as_bool).unwrap_or(false);
    let dwell = |s: &Value| s.get("dwell_s").and_then(number_of).unwrap_or(0.0);
    let times = model.segment_times();
    let chosen = panels.segment.filter(|i| *i < segments.len());
    let choose = |segment| Action::Panels(PanelState { segment, ..panels });
    Frame::new().fill(floating()).corner_radius(4).inner_margin(Margin::symmetric(8, 5)).show(ui, |ui| {
        ui.set_width(width);
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new(tr("ui-cycle")).small().color(dim())).on_hover_text(tr("ui-cycle-hint"));
            if let Some((times, measured)) = &times {
                let key = if *measured { "ui-cycle-measured" } else { "ui-cycle-planned" };
                let total = numbers::shown(&format!("{:.3} s", times.iter().sum::<f64>()));
                ui.label(RichText::new(model.tr.tr_arg(key, &total)).small().color(dim()));
            }
            // A cycle repeats: with the part held after every segment it is gripped once and never let go.
            if segments.iter().all(carries) {
                ui.label(RichText::new(tr("ui-cycle-never-released")).small().color(ink(noted())));
            }
        });
        // Each bar its narrowest and its share of what is left; without times all alike.
        let shares = times.map_or_else(|| vec![1.0; segments.len()], |(times, _)| times);
        let whole = shares.iter().sum::<f64>().max(1e-9);
        let gap = 2.0;
        let room = (width - segments.len() as f32 * (NARROWEST + gap)).max(0.0);
        let (row, _) = ui.allocate_exact_size(vec2(width, HEIGHT), Sense::hover());
        let mut left = row.left();
        let rects: Vec<egui::Rect> = shares
            .iter()
            .map(|t| {
                let wide = NARROWEST + room * (t / whole) as f32;
                let rect = egui::Rect::from_min_size(pos2(left, row.top()), vec2(wide, HEIGHT));
                left += wide + gap;
                rect
            })
            .collect();
        for (i, (segment, rect)) in segments.iter().zip(&rects).enumerate() {
            let response = ui.interact(*rect, ui.id().with(("cycle-segment", i)), Sense::click_and_drag());
            let name = model.tr.tr_arg("ui-cycle-segment", &(i + 1).to_string());
            response.widget_info(|| egui::WidgetInfo::selected(WidgetType::Button, true, chosen == Some(i), &name));
            let color = if carries(segment) { planned() } else { measured() };
            let painter = ui.painter().with_clip_rect(*rect);
            painter.rect_filled(*rect, 3.0, color.gamma_multiply(if response.hovered() { 0.45 } else { 0.3 }));
            // The dwell at its end, darker.
            let rest = (dwell(segment) / shares[i].max(1e-9)).clamp(0.0, 1.0) as f32;
            let still = egui::Rect::from_min_max(pos2(rect.right() - rest * rect.width(), rect.top()), rect.max);
            painter.rect_filled(still, 3.0, color.gamma_multiply(0.3));
            if chosen == Some(i) {
                painter.rect_stroke(*rect, 3.0, Stroke::new(1.5, chalk()), egui::StrokeKind::Inside);
            }
            let font = egui::TextStyle::Small.resolve(ui.style());
            painter.text(rect.center(), Align2::CENTER_CENTER, (i + 1).to_string(), font, chalk());
            if let Some((now, along)) = model.segment_now().filter(|_| live)
                && now == i
            {
                let x = rect.left() + rect.width() * (along / shares[i].max(1e-9)).clamp(0.0, 1.0) as f32;
                painter.line_segment([pos2(x, rect.top()), pos2(x, rect.bottom())], Stroke::new(2.0, chalk()));
            }
            if response.clicked() {
                actions.push(choose(if chosen == Some(i) { None } else { Some(i) }));
            }
            if response.drag_stopped()
                && let Some(at) = response.interact_pointer_pos()
                && let Some(to) = rects.iter().position(|r| at.x <= r.right() + gap).or(Some(rects.len() - 1))
                && to != i
            {
                let mut moved = segments.clone();
                let segment = moved.remove(i);
                moved.insert(to, segment);
                actions.push(Action::Segments(moved, None));
                actions.push(choose(Some(to)));
            }
            response.on_hover_text(format!("{name}\n{}", tr("ui-cycle-segment-hint")));
        }
        if let Some(i) = chosen {
            segment(ui, model, &segments, i, &choose, actions);
        }
    });
}

/// The values of segment `i` under the bars: its target, dwell, payload and, where the machine has valves, what it
/// commands and waits for; and the buttons to double it and to take it out.
fn segment(
    ui: &mut Ui,
    model: &Model,
    segments: &[Value],
    i: usize,
    choose: &dyn Fn(Option<usize>) -> Action,
    actions: &mut Vec<Action>,
) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let Some(Value::Table(before)) = segments.get(i) else { return };
    let mut table = before.clone();
    ui.horizontal_wrapped(|ui| {
        ui.strong(model.tr.tr_arg("ui-cycle-segment", &(i + 1).to_string()));
        if let Some(Value::Array(target)) = table.get_mut("target") {
            for (axis, value) in model.session.axes.iter().zip(target) {
                let Some(mut at) = number_of(value) else { continue };
                let drag = drag(&mut at).speed(0.005).range(axis.min..=axis.max).max_decimals(4);
                let label = ui.label(format!("{} [{}]", tr(axis.key), axis.unit));
                if ui.add(drag).labelled_by(label.id).changed() {
                    *value = Value::Float(at);
                }
            }
        }
        let label = ui.label(tr("ui-cycle-dwell"));
        let mut rest = table.get("dwell_s").and_then(number_of).unwrap_or(0.0);
        let drag = drag(&mut rest).speed(0.005).range(0.0..=1e4).max_decimals(3);
        if ui.add(drag).labelled_by(label.id).changed() {
            table.insert("dwell_s".into(), Value::Float(rest));
        }
        let mut carries = table.get("payload").and_then(Value::as_bool).unwrap_or(false);
        if ui.checkbox(&mut carries, tr("ui-cycle-payload")).on_hover_text(tr("ui-cycle-payload-hint")).changed() {
            table.insert("payload".into(), Value::Boolean(carries));
        }
        if let Some(points) = table.get("via").and_then(Value::as_array) {
            ui.label(RichText::new(model.tr.tr_arg("ui-cycle-via", &points.len().to_string())).color(dim()));
        }
        for valve in model.with_machine(|m: &dyn Machine| m.valves()).unwrap_or_default().into_iter().map(|(id, _)| id)
        {
            valve_fields(ui, model, &mut table, &valve);
        }
        if ui.button(tr("ui-cycle-double")).clicked() {
            let mut more = segments.to_vec();
            more.insert(i + 1, segments[i].clone());
            actions.push(Action::Segments(more, None));
            actions.push(choose(Some(i + 1)));
        }
        // A cycle has at least one segment.
        if ui.add_enabled(segments.len() > 1, egui::Button::new(tr("ui-path-remove"))).clicked() {
            actions.push(Action::RemoveWaypoint(i));
            actions.push(choose(None));
        }
    });
    if table != *before {
        let mut changed = segments.to_vec();
        changed[i] = Value::Table(table);
        // A drag of a number is one step to undo.
        actions.push(Action::Segments(changed, Some(format!("cycle.segment.{i}"))));
    }
}

/// What a segment does with one valve: the command it gives on arrival, and the end sensors it waits for.
fn valve_fields(ui: &mut Ui, model: &Model, table: &mut toml::Table, valve: &str) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let command = |t: &toml::Table| t.get("valves")?.get(valve)?.as_str().map(String::from);
    let now = command(table).unwrap_or_default();
    let mut next = now.clone();
    let shown = |command: &str| tr(&format!("ui-cycle-valve-{}", if command.is_empty() { "keep" } else { command }));
    ui.label(model.tr.tr_arg("ui-cycle-valve", valve));
    ComboBox::from_id_salt(("cycle-valve", valve)).selected_text(shown(&now)).show_ui(ui, |ui| {
        for command in ["", "extend", "retract", "centre"] {
            ui.selectable_value(&mut next, command.to_string(), shown(command));
        }
    });
    if next != now {
        let mut valves = table.get("valves").and_then(Value::as_table).cloned().unwrap_or_default();
        if next.is_empty() {
            valves.remove(valve);
        } else {
            valves.insert(valve.into(), Value::String(next));
        }
        set_or_drop(table, "valves", (!valves.is_empty()).then_some(Value::Table(valves)));
    }
    for end in ["extended", "retracted"] {
        let sensor = Value::String(format!("{valve}.{end}"));
        let mut list = table.get("wait").and_then(Value::as_array).cloned().unwrap_or_default();
        let mut waits = list.contains(&sensor);
        if ui.checkbox(&mut waits, tr(&format!("ui-cycle-wait-{end}"))).changed() {
            list.retain(|s| *s != sensor);
            if waits {
                list.push(sensor);
            }
            set_or_drop(table, "wait", (!list.is_empty()).then_some(Value::Array(list)));
        }
    }
}

/// Sets `key`, or takes it out where there is nothing to say, so that a segment stays as a person would write it.
fn set_or_drop(table: &mut toml::Table, key: &str, value: Option<Value>) {
    match value {
        Some(value) => drop(table.insert(key.into(), value)),
        None => drop(table.remove(key)),
    }
}
