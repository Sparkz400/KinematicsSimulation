//! The lessons in the simple mode's panel: the list to pick one from, and the one under way in place of the panel's
//! steps: its text, what was measured here and before, a value to turn where the step has a goal, and the way on.

use super::*;
use sim_app::lesson::{Goal, MEASURES, lessons};
use sim_app::model::Course;
use sim_app::simple::decimal;

/// The lessons to pick from.
pub fn list(ui: &mut Ui, model: &Model, actions: &mut Vec<Action>) {
    for (i, lesson) in lessons().iter().enumerate() {
        let title = format!("{}. {}", i + 1, model.tr.tr(&format!("lesson-{}", lesson.id)));
        let button = egui::Button::new(title).min_size(vec2(ui.available_width(), 28.0));
        if ui.add(button).clicked() {
            actions.push(Action::Lesson(Some(i)));
        }
    }
}

/// A measured value as the simple mode writes numbers, with its unit.
fn written(model: &Model, name: &str, value: f64) -> String {
    let unit = MEASURES.iter().find(|(measure, _)| *measure == name).map_or("", |(_, unit)| unit);
    let (scale, prefix) = display_scale(value.abs(), unit);
    let shown = value * scale;
    let decimals = match shown.abs() {
        v if v >= 100.0 => 0,
        v if v >= 10.0 => 1,
        _ => 2,
    };
    format!("{} {prefix}{}", decimal(&model.tr, shown, decimals), unit.replace("^2", "²")).trim_end().to_string()
}

/// What the step measured, beside what the step it is compared with did.
fn values(ui: &mut Ui, model: &Model, course: &Course) {
    let step = &course.lesson.step[course.step];
    let of = |i: usize, name: &str| {
        let k = course.lesson.step[i].show.iter().position(|s| s == name)?;
        course.measured[i].as_ref()?.get(k).copied()
    };
    egui::Grid::new("lesson-values").num_columns(3).spacing([14.0, 4.0]).show(ui, |ui| {
        for name in &step.show {
            ui.add(Label::new(model.tr.tr(&format!("lesson-measure-{name}"))).wrap());
            let before = course.lesson.against(course.step).and_then(|i| of(i, name));
            ui.label(RichText::new(before.map_or(String::new(), |v| written(model, name, v))).color(dim()));
            match of(course.step, name) {
                Some(v) => ui.label(RichText::new(written(model, name, v)).size(sized(16.0)).strong()),
                None => ui.spinner(),
            };
            ui.end_row();
        }
    });
}

/// The value to turn, what it has to reach and where it is.
fn goal(ui: &mut Ui, model: &Model, course: &Course, id: &str, goal: &Goal, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let label = tr(&goal.label);
    ui.label(format!("{label} {}", goal.unit).trim_end());
    // Kept here while it is dragged: every change measures anew, so only the value let go of is taken.
    let kept = ui.make_persistent_id(("lesson-goal", id));
    let mut value = ui.data(|d| d.get_temp::<f64>(kept)).unwrap_or(course.value);
    ui.spacing_mut().slider_width = (ui.available_width() - 80.0).max(80.0);
    let slider = slide(&mut value, goal.min..=goal.max).trailing_fill(true).logarithmic(goal.max > 40.0 * goal.min);
    let response = ui.add(slider.max_decimals(if goal.max < 1.0 { 5 } else { 1 }));
    response.widget_info(|| egui::WidgetInfo::slider(ui.is_enabled(), value, label.clone()));
    if response.is_pointer_button_down_on() || response.has_focus() {
        ui.data_mut(|d| d.insert_temp(kept, value));
    }
    let let_go = response.drag_stopped() || response.lost_focus() || !response.is_pointer_button_down_on();
    if let_go && value != course.value {
        actions.push(Action::LessonValue(value));
    }
    if !response.is_pointer_button_down_on() && !response.has_focus() {
        ui.data_mut(|d| d.remove::<f64>(kept));
    }
    ui.horizontal_wrapped(|ui| {
        let (key, wanted) = match (goal.at_most, goal.at_least) {
            (Some(most), _) => ("lesson-at-most", most),
            (_, least) => ("lesson-at-least", least.unwrap_or_default()),
        };
        let wanted = model.tr.tr_arg(key, &written(model, &goal.measure, wanted));
        ui.label(format!("{}: {wanted}", tr(&format!("lesson-measure-{}", goal.measure))));
        match course.reached {
            Some(v) => {
                let color = if goal.met(v) { passing() } else { over_limit() };
                ui.label(RichText::new(written(model, &goal.measure, v)).strong().color(ink(color)));
            }
            None if course.measuring() => {
                ui.spinner();
            }
            None => {}
        }
    });
}

/// The lesson under way.
pub fn panel(ui: &mut Ui, model: &Model, course: &Course, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let (id, i, steps) = (course.lesson.id, course.step, course.lesson.step.len());
    ScrollArea::vertical().id_salt("lesson").auto_shrink([false, false]).show(ui, |ui| {
        Frame::new().inner_margin(Margin { left: 5, right: 12, top: 5, bottom: 5 }).show(ui, |ui| {
            ui.label(RichText::new(format!("{}  {} / {steps}", tr("lesson"), i + 1)).color(dim()));
            ui.add(Label::new(RichText::new(tr(&format!("lesson-{id}"))).size(sized(20.0)).strong()).wrap());
            ui.add_space(6.0);
            ui.add(Label::new(RichText::new(tr(&format!("lesson-{id}-{}", i + 1))).size(sized(15.0))).wrap());
            ui.add_space(10.0);
            values(ui, model, course);
            if let Some(it) = course.goal() {
                ui.add_space(10.0);
                goal(ui, model, course, &format!("{id}-{i}"), it, actions);
                if course.done() {
                    let done = RichText::new(tr(&format!("lesson-{id}-{}-done", i + 1))).color(ink(passing()));
                    ui.add(Label::new(done).wrap());
                } else if ui.button(tr("lesson-show-me")).on_hover_text(tr("lesson-show-me-hint")).clicked() {
                    actions.push(Action::LessonValue(it.solution));
                }
            }
            ui.add_space(14.0);
            ui.horizontal(|ui| {
                let last = i + 1 == steps;
                let next = RichText::new(tr(if last { "lesson-finish" } else { "lesson-next" })).strong();
                let next = egui::Button::new(next.color(Color32::from_rgb(20, 24, 28))).fill(measured());
                if ui.add(next).clicked() {
                    actions.push(if last { Action::Lesson(None) } else { Action::LessonStep(i + 1) });
                }
                if i > 0 && ui.button(tr("simple-hint-back")).clicked() {
                    actions.push(Action::LessonStep(i - 1));
                }
                if !last && ui.button(tr("lesson-stop")).on_hover_text(tr("lesson-stop-hint")).clicked() {
                    actions.push(Action::Lesson(None));
                }
            });
        });
    });
}
