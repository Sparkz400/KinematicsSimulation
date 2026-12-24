//! The simple mode's look: a bar with the switch to the expert's panels, one panel with three steps (what to move, the
//! task, the result) and the faults to try out, and the first-run hints. What the numbers mean and how they are worked
//! out is in `sim_app::simple` and the model; every text comes from the translation files, the machines' cards from the
//! machines' own.

use super::*;
use sim_app::model::{Outcome, Verdicts};
use sim_app::simple::{Dial, Figures, GROUPS, Light, Offer, decimal, explained, fault_key};

/// What the simple mode keeps between frames, besides what it shows of the config (`Model::simple`).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Look {
    /// The group of machines whose cards are open (its place in `GROUPS`).
    pub group: Option<usize>,
    /// The first-run hint shown, from 0; `None`: seen or skipped.
    pub hint: Option<usize>,
    /// The price of a kWh and the hours a machine runs in a year, where the user has set them.
    pub price: Option<f64>,
    pub hours: Option<f64>,
    /// "I have a task" is open in place of the machines' cards.
    pub task: bool,
    /// The lessons are.
    pub lessons: bool,
}

/// The price of a kWh and the hours of a year until the user sets them: [estimate] what industry pays in the EU, about,
/// and two shifts on 250 days.
const PRICE: f64 = 0.2;
const HOURS: f64 = 4000.0;

/// How many first-run hints there are: `simple-hint-1` to `-4`, one for each part of the panel.
const HINTS: usize = 4;

/// The panel's width in a window `width` wide.
pub fn panel_width(width: f32) -> f32 {
    (width * 0.31).clamp(380.0, 480.0).max(sized(380.0)).min(0.6 * width)
}

/// A machine's card text: its plain name (""), what it does ("-what") or what it is good for ("-for"). A machine file
/// has none: its name, and what a machine file is.
fn card(model: &Model, entry: &MachineEntry, part: &str) -> String {
    let key = if entry.simple.is_empty() {
        if part.is_empty() { entry.key.to_string() } else { format!("simple-machine-file{part}") }
    } else {
        format!("{}-simple{part}", entry.key)
    };
    model.tr.tr(&key).to_string()
}

/// The switch between the two modes, at the start of the bar in both.
pub fn mode_switch(ui: &mut Ui, model: &Model, panels: PanelState, actions: &mut Vec<Action>) {
    ui.scope(|ui| {
        ui.spacing_mut().item_spacing.x = 2.0;
        for (simple, key) in [(true, "simple-mode"), (false, "simple-mode-expert")] {
            let button = egui::Button::new(model.tr.tr(key)).selected(panels.simple == simple);
            let button = ui.add(button).on_hover_text(model.tr.tr(&format!("{key}-hint")));
            if button.clicked() && panels.simple != simple {
                actions.push(Action::Panels(PanelState { simple, ..panels }));
            }
        }
    });
    ui.separator();
}

/// The bar on top in the simple mode.
pub fn bar(ui: &mut Ui, model: &Model, panels: PanelState, recording: bool, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    ui.horizontal_centered(|ui| {
        mode_switch(ui, model, panels, actions);
        options::buttons(ui, model, panels, actions);
        language(ui, model, actions);
        let mut light = panels.light;
        if ui.checkbox(&mut light, tr("ui-theme-light")).changed() {
            actions.push(Action::Panels(PanelState { light, ..panels }));
        }
        ui.separator();
        if ui.button(tr(if model.paused { "ui-resume" } else { "ui-pause" })).clicked() {
            actions.push(Action::Pause(!model.paused));
        }
        recording_sign(ui, model, recording, actions);
        catching_up(ui, model, actions);
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            if ui.button(tr("simple-hints-again")).on_hover_text(tr("simple-hints-again-hint")).clicked() {
                let look = Look { hint: Some(0), ..panels.look };
                actions.push(Action::Panels(PanelState { look, ..panels }));
            }
        });
    });
}

/// The heading of a step: its number in a disc, and the question.
fn step(ui: &mut Ui, number: usize, title: &str) {
    ui.horizontal(|ui| {
        let (rect, _) = ui.allocate_exact_size(egui::Vec2::splat(sized(24.0)), Sense::hover());
        ui.painter().circle_filled(rect.center(), sized(12.0), measured());
        let font = FontId::proportional(sized(15.0));
        let ink = Color32::from_rgb(20, 24, 28);
        ui.painter().text(rect.center(), egui::Align2::CENTER_CENTER, number, font, ink);
        ui.label(RichText::new(title).size(sized(18.0)).strong());
    });
}

/// A small picture for a group of machines, drawn from lines.
fn pictogram(ui: &Ui, group: &str, rect: Rect, color: Color32) {
    let p = ui.painter();
    let line = Stroke::new(2.0, color);
    // In a square of 28 by 28 with its middle at 0.
    let at = |x: f32, y: f32| rect.center() + vec2(x, y) * rect.height() / 28.0;
    let path = |points: &[(f32, f32)]| {
        for pair in points.windows(2) {
            p.line_segment([at(pair[0].0, pair[0].1), at(pair[1].0, pair[1].1)], line);
        }
    };
    let square = |x: f32, y: f32, half: f32| {
        p.rect_filled(Rect::from_min_max(at(x - half, y - half), at(x + half, y + half)), 1.5, color);
    };
    match group {
        // A part on a line, and an arrow along it.
        "move" => {
            path(&[(-13.0, 9.0), (13.0, 9.0)]);
            square(-7.0, 2.0, 4.5);
            path(&[(1.0, 2.0), (12.0, 2.0)]);
            path(&[(8.0, -2.0), (12.0, 2.0), (8.0, 6.0)]);
        }
        // Up, over and down.
        "pick" => {
            path(&[(-10.0, 5.0), (-10.0, -8.0), (10.0, -8.0), (10.0, 5.0)]);
            path(&[(6.0, 1.0), (10.0, 5.0), (14.0, 1.0)]);
            square(-10.0, 9.0, 3.5);
        }
        // A weight on a hook.
        "heavy" => {
            path(&[(0.0, -13.0), (0.0, -5.0)]);
            path(&[(-9.0, 11.0), (-5.0, -4.0), (5.0, -4.0), (9.0, 11.0), (-9.0, 11.0)]);
        }
        // Round about.
        "turn" => {
            let circle: Vec<(f32, f32)> =
                (0..=20).map(|i| (i as f32 * 0.25 - 0.6).sin_cos()).map(|(s, c)| (10.0 * c, 10.0 * s)).collect();
            path(&circle);
            let end = circle[circle.len() - 1];
            path(&[(end.0 - 5.0, end.1 + 1.0), end, (end.0 + 1.0, end.1 + 6.0)]);
            square(0.0, 0.0, 3.0);
        }
        // A tool coming down on a part.
        _ => {
            path(&[(0.0, -13.0), (0.0, 1.0)]);
            path(&[(-4.0, -3.0), (0.0, 1.0), (4.0, -3.0)]);
            path(&[(-12.0, 11.0), (12.0, 11.0)]);
            square(0.0, 6.0, 3.5);
        }
    }
}

/// Step 1: the machine shown, and the cards of the others behind five buttons for what they are for.
fn machines(ui: &mut Ui, model: &Model, panels: PanelState, actions: &mut Vec<Action>) {
    let look = panels.look;
    let text =
        RichText::new(model.tr.tr(if look.task { "simple-task-close" } else { "simple-task-title" })).size(sized(15.0));
    let button = egui::Button::new(text).selected(look.task);
    if wide(ui, button, 32.0).on_hover_text(model.tr.tr("simple-task-what")).clicked() {
        actions.push(Action::Panels(PanelState { look: Look { task: !look.task, lessons: false, ..look }, ..panels }));
    }
    ui.add_space(4.0);
    let text = RichText::new(model.tr.tr(if look.lessons { "lessons-close" } else { "lessons" })).size(sized(15.0));
    let button = egui::Button::new(text).selected(look.lessons);
    if wide(ui, button, 32.0).on_hover_text(model.tr.tr("lessons-what")).clicked() {
        let look = Look { lessons: !look.lessons, task: false, ..look };
        actions.push(Action::Panels(PanelState { look, ..panels }));
    }
    ui.add_space(4.0);
    if look.lessons {
        ui.add(Label::new(RichText::new(model.tr.tr("lessons-what")).color(dim())).wrap());
        lesson::list(ui, model, actions);
        return;
    }
    if look.task {
        ui.add(Label::new(RichText::new(model.tr.tr("simple-task-what")).color(dim())).wrap());
        let mut inputs = model.inputs.clone();
        design::form(ui, model, &mut inputs.task, false);
        if inputs != model.inputs {
            actions.push(Action::Inputs(inputs));
        }
        design::run(ui, model, actions);
        design::proposals(ui, model, actions);
        return;
    }
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 4.0;
        let width = (ui.available_width() - 4.0 * 4.0) / GROUPS.len() as f32;
        for (i, group) in GROUPS.iter().enumerate() {
            let name = model.tr.tr(&format!("simple-use-{group}")).to_string();
            let open = look.group == Some(i);
            let button = egui::Button::new("").selected(open).min_size(vec2(width, 54.0));
            let response = ui.add(button).on_hover_text(model.tr.tr(&format!("simple-use-{group}-hint")));
            response.widget_info(|| {
                egui::WidgetInfo::selected(egui::WidgetType::Button, ui.is_enabled(), open, name.clone())
            });
            let rect = response.rect;
            let color = if open { ui.visuals().selection.stroke.color } else { chalk() };
            let picture = Rect::from_center_size(rect.center_top() + vec2(0.0, 19.0), vec2(28.0, 28.0));
            pictogram(ui, group, picture, color);
            let font = FontId::proportional(sized(12.5));
            ui.painter().text(rect.center_bottom() - vec2(0.0, 10.0), egui::Align2::CENTER_CENTER, name, font, chalk());
            if response.clicked() {
                let look = Look { group: (!open).then_some(i), ..look };
                actions.push(Action::Panels(PanelState { look, ..panels }));
            }
        }
    });
    let Some(group) = look.group.and_then(|i| GROUPS.get(i)) else {
        machine_card(ui, model, model.entry, true);
        return;
    };
    for entry in MACHINES.iter().filter(|entry| Offer::of(entry).group == *group) {
        if machine_card(ui, model, entry, entry.id == model.entry.id).clicked() {
            // The machine shown stays as it is set; the cards close either way.
            actions.push(Action::Panels(PanelState { look: Look { group: None, ..look }, ..panels }));
            if entry.id != model.entry.id {
                actions.push(Action::Machine(entry));
            }
        }
    }
}

/// A machine's card: its name, what it does and what it is good for. The machine shown has a frame in the accent.
fn machine_card(ui: &mut Ui, model: &Model, entry: &'static MachineEntry, shown: bool) -> egui::Response {
    let id = ui.make_persistent_id(("machine-card", entry.id));
    let hovered = ui.ctx().read_response(id).is_some_and(|r| r.hovered());
    let stroke = if shown || hovered { measured() } else { machined() };
    let name = card(model, entry, "");
    let frame = Frame::new().fill(inset()).stroke(Stroke::new(1.0, stroke)).corner_radius(5).inner_margin(10);
    let rect = frame
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.spacing_mut().item_spacing.y = 3.0;
            let line = |text: RichText| Label::new(text).wrap().selectable(false);
            ui.add(line(RichText::new(&name).size(sized(15.0)).strong()));
            ui.add(line(RichText::new(card(model, entry, "-what"))));
            ui.add(line(RichText::new(card(model, entry, "-for")).color(dim())));
        })
        .response
        .rect;
    let response = ui.interact(rect, id, Sense::click());
    response.widget_info(|| egui::WidgetInfo::selected(egui::WidgetType::Button, ui.is_enabled(), shown, name.clone()));
    response
}

/// How many decimals a slider's value has: enough to tell a hundredth of its range apart.
fn decimals(dial: &Dial) -> usize {
    match dial.max - dial.min {
        range if range >= 50.0 => 0,
        range if range >= 5.0 => 1,
        _ => 2,
    }
}

/// A number of the simple mode to type or drag, written and read with the language's decimal mark.
fn number_field<'a>(model: &'a Model, value: &'a mut f64, decimals: usize) -> DragValue<'a> {
    drag(value).custom_formatter(move |x, _| decimal(&model.tr, x, decimals))
}

/// Step 2: the sliders of the machine's task.
fn task(ui: &mut Ui, model: &Model, dials: &[Dial], actions: &mut Vec<Action>) {
    if dials.is_empty() {
        ui.add(Label::new(RichText::new(model.tr.tr("simple-no-sliders")).color(dim())).wrap());
    }
    for dial in dials {
        let tr = |suffix: &str| model.tr.tr(&format!("simple-slider-{}{suffix}", dial.kind)).to_string();
        let decimals = decimals(dial);
        let mut value = dial.value;
        ui.push_id(("dial", dial.slider), |ui| {
            ui.spacing_mut().item_spacing.y = 2.0;
            ui.horizontal(|ui| {
                ui.set_min_height(24.0);
                ui.add(Label::new(tr("")).selectable(false)).on_hover_text(tr("-hint"));
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    let field = number_field(model, &mut value, decimals)
                        .range(dial.min..=dial.max)
                        .speed((dial.max - dial.min) / 300.0)
                        .suffix(format!(" {}", dial.unit));
                    ui.add(field).on_hover_text(tr("-hint"));
                });
            });
            ui.spacing_mut().slider_width = ui.available_width();
            let slider = slide(&mut value, dial.min..=dial.max).show_value(false).trailing_fill(true);
            let response = ui.add(slider);
            response.widget_info(|| egui::WidgetInfo::slider(ui.is_enabled(), value, tr("")));
            response.on_hover_text(tr("-hint"));
        });
        if value != dial.value {
            actions.push(Action::Dial(dial.slider, value));
        }
    }
    if model.simple.refused {
        ui.add(Label::new(RichText::new(model.tr.tr("simple-not-taken")).color(ink(noted()))).wrap());
    }
}

/// The traffic light: three lamps, the one that is on in its colour; none is on without a result.
fn lamps(ui: &mut Ui, model: &Model, light: Option<Light>) {
    let (rect, response) = ui.allocate_exact_size(vec2(30.0, 78.0), Sense::hover());
    ui.painter().rect_filled(rect, 8.0, Color32::from_rgb(22, 25, 29));
    let lamps = [(Light::Red, over_limit()), (Light::Amber, planned()), (Light::Green, passing())];
    for (i, (lamp, color)) in lamps.into_iter().enumerate() {
        let at = rect.center_top() + vec2(0.0, 15.0 + 24.0 * i as f32);
        if light == Some(lamp) {
            ui.painter().circle_filled(at, 12.5, color.gamma_multiply(0.35));
            ui.painter().circle_filled(at, 9.5, color);
        } else {
            ui.painter().circle_filled(at, 9.5, Color32::from_rgb(52, 57, 63));
        }
    }
    // The colour in words too, for who cannot tell them apart.
    let key = match light {
        Some(Light::Red) => "simple-light-red",
        Some(Light::Amber) => "simple-light-amber",
        Some(Light::Green) => "simple-light-green",
        None => "simple-light-off",
    };
    let words = model.tr.tr(key);
    response.widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Label, true, words));
    response.on_hover_text(words);
}

/// A big figure: its value over its name, with an explanation on hover.
fn figure(ui: &mut Ui, model: &Model, width: f32, value: String, key: &str) {
    let frame = Frame::new().fill(inset()).corner_radius(5).inner_margin(Margin::symmetric(10, 7));
    let shown = frame.show(ui, |ui| {
        ui.set_width(width - 20.0);
        ui.vertical(|ui| {
            ui.spacing_mut().item_spacing.y = 1.0;
            ui.add(Label::new(RichText::new(value).size(sized(20.0)).strong()).selectable(false).truncate());
            let name = RichText::new(model.tr.tr(key)).size(sized(12.5)).color(dim());
            ui.add(Label::new(name).selectable(false).wrap());
        });
    });
    shown.response.on_hover_text(model.tr.tr(&format!("{key}-hint")));
}

/// An energy in the unit a layperson meets: Wh, or J where it is less than a tenth of one.
fn energy(model: &Model, joules: f64) -> String {
    if joules.abs() < 360.0 {
        format!(
            "{} {}",
            decimal(&model.tr, joules, if joules.abs() < 10.0 { 1 } else { 0 }),
            model.tr.tr("simple-unit-j")
        )
    } else {
        format!("{} {}", decimal(&model.tr, joules / 3600.0, 2), model.tr.tr("simple-unit-wh"))
    }
}

/// The big figures, two in a row, and what the yearly cost is worked out from.
fn figures(ui: &mut Ui, model: &Model, panels: PanelState, figures: Figures, actions: &mut Vec<Action>) {
    let look = panels.look;
    let (mut price, mut hours) = (look.price.unwrap_or(PRICE), look.hours.unwrap_or(HOURS));
    let parts = model.simple.shown.as_ref().is_some_and(|s| s.offer.parts > 0.0);
    let off = match figures.off_target {
        Some((m, false)) => {
            let places = if m < 1e-3 {
                3
            } else if m < 1e-2 {
                2
            } else {
                0
            };
            format!("{} {}", decimal(&model.tr, m * 1e3, places), "mm")
        }
        Some((rad, true)) => format!("{} °", decimal(&model.tr, rad.to_degrees(), 3)),
        None => model.tr.tr("simple-not-measured").to_string(),
    };
    let shown = [
        (format!("{} {}", decimal(&model.tr, figures.cycle_s, 2), "s"), "simple-figure-time"),
        (decimal(&model.tr, figures.per_hour, 0), if parts { "simple-figure-parts" } else { "simple-figure-cycles" }),
        (energy(model, figures.energy_j), "simple-figure-energy"),
        (format!("{} €", decimal(&model.tr, figures.cost_per_year(hours, price), 0)), "simple-figure-cost"),
        (off, "simple-figure-accuracy"),
    ];
    for row in shown.chunks(2) {
        let width = (ui.available_width() - 8.0 * (row.len() - 1) as f32) / row.len() as f32;
        ui.horizontal_top(|ui| {
            ui.spacing_mut().item_spacing.x = 8.0;
            for (value, key) in row {
                figure(ui, model, width, value.clone(), key);
            }
        });
    }
    let before = (price, hours);
    ui.label(RichText::new(model.tr.tr("simple-price")).color(dim())).on_hover_text(model.tr.tr("simple-price-hint"));
    ui.horizontal(|ui| {
        ui.add(
            number_field(model, &mut price, 2)
                .range(0.0..=10.0)
                .speed(0.005)
                .suffix(format!(" {}", model.tr.tr("simple-unit-price"))),
        );
        let suffix = format!(" {}", model.tr.tr("simple-hours"));
        ui.add(number_field(model, &mut hours, 0).range(0.0..=8760.0).speed(20.0).suffix(suffix));
    });
    if (price, hours) != before {
        let look = Look { price: Some(price), hours: Some(hours), ..look };
        actions.push(Action::Panels(PanelState { look, ..panels }));
    }
}

/// A result in words: the light with its sentences, the way out where something fails, and the figures. A `rough` one says
/// that it is, and leaves what builds on the result to the final one.
fn verdict(ui: &mut Ui, model: &Model, panels: PanelState, found: &Verdicts, rough: bool, actions: &mut Vec<Action>) {
    if rough {
        ui.add(Label::new(RichText::new(model.tr.tr("simple-rough")).color(ink(measured()))).wrap());
        ui.horizontal(|ui| job_bar(ui, model, JobRef::Analysis(Analysis::Cycle), 120.0, actions));
        ui.add_space(4.0);
    }
    let nothing_wrong = [model.tr.tr("simple-rough-ok").to_string()];
    let sentences = if rough && found.light != Light::Red { &nothing_wrong[..] } else { &found.sentences };
    ui.horizontal_top(|ui| {
        lamps(ui, model, Some(found.light));
        ui.vertical(|ui| {
            for (i, sentence) in sentences.iter().enumerate() {
                let text =
                    if i == 0 { RichText::new(sentence).size(sized(16.0)).strong() } else { RichText::new(sentence) };
                let mut lines = explained(&model.tr, sentence);
                if i == 0 && !found.technical.is_empty() {
                    lines.push(model.tr.tr_arg("simple-technical", &format!("\n{}", found.technical.join("\n"))));
                }
                let label = ui.add(Label::new(text).wrap());
                if !lines.is_empty() {
                    label.on_hover_text(lines.join("\n\n"));
                }
            }
        });
    });
    if found.light == Light::Red && !rough && model.job_progress(JobRef::Fix).is_none() {
        let button = egui::Button::new(RichText::new(model.tr.tr("simple-fix")).size(sized(15.0)));
        let button = wide(ui, button.stroke(Stroke::new(1.0, measured())), 32.0);
        if button.on_hover_text(model.tr.tr("simple-fix-hint")).clicked() {
            actions.push(Action::MakeItWork);
        }
    }
    if let Some(answer) = model.no_fix() {
        Frame::new().fill(inset()).corner_radius(5).inner_margin(10).show(ui, |ui| {
            ui.set_width(ui.available_width());
            for line in answer {
                ui.add(Label::new(line).wrap());
            }
        });
    }
    ui.add_space(4.0);
    let Some(shown) = found.figures else {
        ui.add(Label::new(RichText::new(model.tr.tr("simple-figures-red")).color(dim())).wrap());
        return;
    };
    figures(ui, model, panels, shown, actions);
    if rough {
        return;
    }
    let why = sim_app::search_views::ViewJob::Why;
    if model.views.running(why) {
        ui.horizontal(|ui| job_bar(ui, model, JobRef::View(why), 180.0, actions));
    } else if wide(ui, egui::Button::new(model.tr.tr("simple-why")), 30.0)
        .on_hover_text(model.tr.tr("simple-why-hint"))
        .clicked()
    {
        actions.push(Action::RunView(why));
    }
    design::answer(ui, model, 3, actions);
    if found.estimates {
        let note = RichText::new(model.tr.tr("simple-estimates")).size(sized(12.5)).color(dim());
        ui.add(Label::new(note).wrap()).on_hover_text(model.tr.tr("simple-estimates-hint"));
    }
}

/// A button as wide as the panel, its text in the middle.
fn wide(ui: &mut Ui, button: egui::Button, height: f32) -> egui::Response {
    ui.add_sized(vec2(ui.available_width(), height), button)
}

/// Step 3: Start, and what came out.
fn result(ui: &mut Ui, model: &Model, panels: PanelState, outcome: &Outcome, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let fixing = model.job_progress(JobRef::Fix).is_some();
    let text = RichText::new(tr(if matches!(outcome, Outcome::None) { "simple-start" } else { "simple-start-again" }));
    let text = text.size(sized(16.0)).strong().color(Color32::from_rgb(20, 24, 28));
    let start = egui::Button::new(text).fill(measured());
    if ui.add_enabled_ui(!fixing, |ui| wide(ui, start, 36.0)).inner.on_hover_text(tr("simple-start-hint")).clicked() {
        actions.push(Action::StartSimple);
    }
    ui.add_space(4.0);
    if let Some(fix) = &model.simple.fixed {
        Frame::new().fill(inset()).corner_radius(5).inner_margin(10).show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.label(RichText::new(tr("simple-fixed")).strong());
            for step in model.fix_steps(fix) {
                ui.add(Label::new(format!("• {step}")).wrap());
            }
            if ui.button(tr("simple-fix-undo")).on_hover_text(tr("simple-fix-undo-hint")).clicked() {
                actions.push(Action::Undo);
                actions.push(Action::StartSimple);
            }
        });
        ui.add_space(4.0);
    }
    if fixing {
        ui.add(Label::new(tr(if model.refining() { "simple-refining" } else { "simple-fixing" })).wrap());
        ui.horizontal(|ui| job_bar(ui, model, JobRef::Fix, 180.0, actions));
        if !model.refining() {
            return;
        }
        ui.add_space(4.0);
    }
    let waiting = match outcome {
        Outcome::Done(found) => return verdict(ui, model, panels, found, false, actions),
        Outcome::Rough(found) => return verdict(ui, model, panels, found, true, actions),
        Outcome::Running => "simple-running",
        Outcome::None => "simple-no-result",
        Outcome::Changed => "simple-changed",
        Outcome::Failed => "simple-failed",
    };
    ui.horizontal_top(|ui| {
        lamps(ui, model, None);
        ui.vertical(|ui| {
            ui.add(Label::new(tr(waiting)).wrap());
            if matches!(outcome, Outcome::Running) {
                ui.horizontal(|ui| job_bar(ui, model, JobRef::Analysis(Analysis::Cycle), 120.0, actions));
            }
        });
    });
}

/// The faults to try out, each with a button that puts it in and takes it out again.
fn faults_to_try(ui: &mut Ui, model: &Model, faults: &[(String, String)], broken: &[bool], actions: &mut Vec<Action>) {
    ui.add(Label::new(RichText::new(model.tr.tr("simple-break-what")).color(dim())).wrap());
    for (i, (fault, broken)) in faults.iter().zip(broken).enumerate() {
        let key = fault_key(fault);
        ui.horizontal(|ui| {
            let button = model.tr.tr(if *broken { "simple-repair" } else { "simple-break" });
            let button = egui::Button::new(button).selected(*broken).min_size(vec2(92.0, 26.0));
            let hint = model.tr.tr(&format!("{key}-hint")).to_string();
            let name = model.tr.tr(&key);
            let response = ui.add(button).on_hover_text(&hint);
            if response.clicked() {
                actions.push(Action::Broken(i, !broken));
            }
            let text = RichText::new(name).color(if *broken { ink(over_limit()) } else { chalk() });
            ui.add(Label::new(text).selectable(false).wrap()).on_hover_text(hint);
        });
    }
}

/// The simple mode's panel.
pub fn panel(ui: &mut Ui, model: &Model, panels: PanelState, scroll: Option<f32>, actions: &mut Vec<Action>) {
    if let Some(course) = &model.course {
        return lesson::panel(ui, model, course, actions);
    }
    let Some(shown) = &model.simple.shown else { return };
    let tr = |key: &str| model.tr.tr(key).to_string();
    let hint = panels.look.hint;
    let outcome = model.outcome();
    // A part of the panel is brought into sight as its hint comes up, and the result as it starts and arrives.
    let sight = ui.make_persistent_id("in-sight");
    let now = (hint, std::mem::discriminant(&outcome));
    let last = ui.data(|d| d.get_temp::<(Option<usize>, std::mem::Discriminant<Outcome>)>(sight));
    ui.data_mut(|d| d.insert_temp(sight, now));
    let new_hint = hint.filter(|_| last.is_none_or(|l| l.0 != hint));
    let news = last.is_some_and(|l| l.1 != now.1) && !matches!(outcome, Outcome::None | Outcome::Changed);
    let part = |ui: &mut Ui, i: usize, contents: &mut dyn FnMut(&mut Ui)| {
        let rect = ui.scope(contents).response.rect;
        if hint == Some(i) {
            let outside = egui::StrokeKind::Outside;
            ui.painter().rect_stroke(rect.expand(4.0), 6.0, Stroke::new(2.0, measured()), outside);
        }
        if new_hint == Some(i) || (news && i == 2) {
            ui.scroll_to_rect(rect.expand(8.0), Some(Align::Min));
        }
        ui.add_space(14.0);
    };
    let area = ScrollArea::vertical().id_salt("simple").auto_shrink([false, false]);
    let area = if let Some(to) = scroll { area.vertical_scroll_offset(to) } else { area };
    area.show(ui, |ui| {
        // Room for the hint's frame, and for the scroll bar beside the cards.
        Frame::new().inner_margin(Margin { left: 5, right: 12, top: 5, bottom: 5 }).show(ui, |ui| {
            if !shown.hidden.is_empty() {
                let first = shown.hidden.iter().take(3).cloned().collect::<Vec<_>>().join("; ");
                let text = match shown.hidden.len() {
                    0..=3 => first,
                    n => format!("{first}; {}", model.tr.tr_arg("simple-hidden-more", &(n - 3).to_string())),
                };
                let text = RichText::new(model.tr.tr_arg("simple-hidden", &text)).color(ink(noted()));
                ui.add(Label::new(text).wrap()).on_hover_text(shown.hidden.join("\n"));
                ui.add_space(8.0);
            }
            part(ui, 0, &mut |ui| {
                step(ui, 1, &tr("simple-step-machine"));
                machines(ui, model, panels, actions);
            });
            part(ui, 1, &mut |ui| {
                step(ui, 2, &tr("simple-step-task"));
                task(ui, model, &shown.dials, actions);
            });
            part(ui, 2, &mut |ui| {
                step(ui, 3, &tr("simple-step-result"));
                result(ui, model, panels, &outcome, actions);
            });
            part(ui, 3, &mut |ui| {
                if !shown.offer.faults.is_empty() {
                    ui.label(RichText::new(tr("simple-break-title")).size(sized(18.0)).strong());
                    faults_to_try(ui, model, &shown.offer.faults, &shown.broken, actions);
                    ui.add_space(10.0);
                }
                let details = egui::Button::new(tr("simple-details"));
                if wide(ui, details, 30.0).on_hover_text(tr("simple-details-hint")).clicked() {
                    actions.push(Action::Panels(PanelState { simple: false, tools: ToolTab::Cycle, ..panels }));
                }
            });
        });
    });
}

/// The first-run hint shown, in a card over the view: its text, on, back and skip.
pub fn hints(ui: &mut Ui, model: &Model, panels: PanelState, actions: &mut Vec<Action>) {
    let Some(i) = panels.look.hint.filter(|_| model.course.is_none()) else { return };
    let tr = |key: &str| model.tr.tr(key).to_string();
    let frame = Frame::new().fill(graphite()).stroke(Stroke::new(1.5, measured())).corner_radius(8).inner_margin(16);
    frame.show(ui, |ui| {
        ui.set_width(330.0);
        ui.label(RichText::new(format!("{} / {HINTS}", i + 1)).color(dim()));
        ui.label(RichText::new(tr(&format!("simple-hint-{}-title", i + 1))).size(sized(18.0)).strong());
        ui.add(Label::new(tr(&format!("simple-hint-{}", i + 1))).wrap());
        ui.add_space(8.0);
        ui.horizontal(|ui| {
            let mut to = |hint: Option<usize>| {
                actions.push(Action::Panels(PanelState { look: Look { hint, ..panels.look }, ..panels }));
            };
            let last = i + 1 >= HINTS;
            let next = RichText::new(tr(if last { "simple-hint-done" } else { "simple-hint-next" }));
            let next = egui::Button::new(next.strong().color(Color32::from_rgb(20, 24, 28))).fill(measured());
            if ui.add(next).clicked() {
                to((!last).then_some(i + 1));
            }
            if i > 0 && ui.button(tr("simple-hint-back")).clicked() {
                to(Some(i - 1));
            }
            if !last && ui.button(tr("simple-hint-skip")).clicked() {
                to(None);
            }
        });
    });
}
