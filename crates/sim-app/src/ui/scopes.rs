//! The scopes and what is measured in them: a plot per quantity and per formula of the user, two cursors with what lies
//! between them, and the formulas' fields.

use super::*;
use egui::CursorIcon;
use egui::text::{LayoutJob, TextFormat};
use sim_app::formula::{FUNCTIONS, Formula, respelled};
use sim_app::scope_math::{LineOf, columns};

/// How near the pointer must be to a cursor to take hold of it, points.
const GRIP: f32 = 6.0;
const CURSORS: [&str; 2] = ["A", "B"];

/// A plot of the scopes: a quantity's signals, or a formula.
struct Shown {
    id: egui::Id,
    /// With its unit, `scale` times what the lines have.
    title: String,
    unit: String,
    scale: f64,
    lines: Vec<Drawn>,
}

struct Drawn {
    of: LineOf,
    name: String,
    /// The line's name with what it shows, for the table of the cursors.
    long: String,
    color: Color32,
    reference: bool,
    trace: Arc<Trace>,
}

fn shown(model: &Model) -> Vec<Shown> {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let signals = &model.session.signals;
    // The unit picked in the top bar (rpm, mm), else the SI unit with a prefix that reads well.
    let readable = |lines: &[Drawn], unit: &str| {
        let stats = lines.iter().filter_map(|l| l.trace.stats.as_ref());
        let peak = stats.fold(0f64, |p, s| p.max(s.min.abs()).max(s.max.abs()));
        model.units.of(unit).unwrap_or_else(|| {
            let (scale, prefix) = display_scale(peak, unit);
            (scale, format!("{prefix}{unit}"))
        })
    };
    let mut found = Vec::new();
    for scope in model.scopes.iter().filter(|s| s.visible) {
        let line = |l: &ScopeLine| {
            let signal = &signals[l.signal];
            let name = tr(&signal.owner_key);
            Drawn {
                of: LineOf::Signal(l.signal),
                long: format!("{name} · {}", tr(&signal.quantity_key)),
                name,
                color: owner_color(model, &signal.owner_key),
                reference: l.reference,
                trace: model.trace(l.signal),
            }
        };
        let lines: Vec<Drawn> = scope.lines.iter().map(line).collect();
        let (scale, unit) = readable(&lines, &scope.unit);
        let title = format!("{} [{unit}]", tr(&scope.quantity_key));
        found.push(Shown { id: egui::Id::new((&scope.quantity_key, &scope.unit)), title, unit, scale, lines });
    }
    for (i, formula) in model.math.formulas.iter().enumerate() {
        let Some(worked) = model.math.worked(i) else { continue };
        let line = Drawn {
            of: LineOf::Formula(i),
            name: formula.name.clone(),
            long: formula.name.clone(),
            color: colours()[i % colours().len()],
            reference: false,
            trace: worked.trace.clone(),
        };
        let lines = vec![line];
        let (scale, unit) = readable(&lines, &worked.unit);
        let title = if unit.is_empty() { formula.name.clone() } else { format!("{} [{unit}]", formula.name) };
        found.push(Shown { id: egui::Id::new(("formula", i)), title, unit, scale, lines });
    }
    found
}

/// The bottom panel's bar: the scopes' menu, window, freeze and export, the cursors and the formulas, a window of their
/// own, and the switch between the live scopes and the kept runs.
fn bar(ui: &mut Ui, model: &Model, panels: PanelState, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    ui.horizontal_wrapped(|ui| {
        for (runs, key) in [(false, "ui-scopes-live"), (true, "ui-scopes-runs")] {
            if ui.selectable_label(panels.runs_view == runs, tr(key)).clicked() && panels.runs_view != runs {
                actions.push(Action::Panels(PanelState { runs_view: runs, ..panels }));
            }
        }
        let mut apart = panels.apart;
        if ui.checkbox(&mut apart, tr("ui-plots-apart")).on_hover_text(tr("ui-plots-apart-hint")).changed() {
            actions.push(Action::Panels(PanelState { apart, ..panels }));
        }
        ui.separator();
        if panels.runs_view {
            ui.label(RichText::new(tr("ui-runs-hint")).color(dim()));
            return;
        }
        ui.menu_button(tr("ui-scopes"), |ui| {
            for (i, scope) in model.scopes.iter().enumerate() {
                let mut visible = scope.visible;
                if ui.checkbox(&mut visible, format!("{} [{}]", tr(&scope.quantity_key), scope.unit)).changed() {
                    actions.push(Action::Scope(i, visible));
                }
            }
        });
        let mut window = model.window_s;
        if named(ui.add(drag(&mut window).speed(0.1).range(0.2..=60.0)), &tr("ui-window")).changed() {
            actions.push(Action::Window(window));
        }
        ui.label(tr("ui-window"));
        let mut frozen = model.frozen.is_some();
        if ui.checkbox(&mut frozen, tr("ui-freeze")).changed() {
            actions.push(Action::Freeze(frozen));
        }
        let mut on = model.math.cursors.is_some();
        if ui.checkbox(&mut on, tr("ui-cursors")).on_hover_text(tr("ui-cursors-hint")).changed() {
            actions.push(Action::Cursors(on.then(|| model.scopes_span()).flatten().map(thirds)));
        }
        let mut formulas = panels.formulas;
        if ui.checkbox(&mut formulas, tr("ui-formulas")).on_hover_text(tr("ui-formulas-hint")).changed() {
            actions.push(Action::Panels(PanelState { formulas, ..panels }));
        }
        if ui.button(tr("ui-export")).clicked() {
            actions.push(Action::Export);
        }
        if model.exporting() {
            ui.spinner();
        }
        if ui.button(tr("ui-runs-keep-live")).on_hover_text(tr("ui-runs-keep-live-hint")).clicked() {
            actions.push(Action::KeepLive);
        }
        if model.scopes.iter().any(|s| s.lines.iter().any(|l| l.reference)) {
            ui.label(RichText::new(tr("ui-dashed")).color(dim()));
        }
    });
}

/// Where the cursors stand when they are switched on.
fn thirds((from, to): (f64, f64)) -> [f64; 2] {
    [1.0, 2.0].map(|third| from + (to - from) * third / 3.0)
}

/// The scopes, under the view or in a window of their own: one plot per quantity with actual values solid and their
/// setpoints dashed, one colour per axis or motor, a shared time axis and cursor, readable units, and what each trace did
/// in the window. Side by side as the panel's width allows. All of it is built from the signal list; the user's formulas
/// follow. The kept runs take their place where the bar switches to them (`runs_view`).
/// The time the timeline shows is a line in every scope, and a click in a scope scrubs the timeline to there.
pub fn scopes(ui: &mut Ui, model: &Model, timeline: Timeline, panels: PanelState, actions: &mut Vec<Action>) {
    bar(ui, model, panels, actions);
    if panels.runs_view {
        return runs_view(ui, model, actions);
    }
    let shown = shown(model);
    let per_row = ((ui.available_width() / 420.0).floor() as usize).clamp(1, 4);
    ScrollArea::vertical().id_salt("scopes").show(ui, |ui| {
        if panels.formulas {
            fields(ui, model, actions);
        }
        if let Some(cursors) = model.math.cursors {
            cursor_row(ui, model, cursors, &shown, actions);
        }
        for chunk in shown.chunks(per_row) {
            // Of a row out of sight only the titles are there (for a screen reader), as high as it was last: its plots took
            // as long as those seen.
            let known = ui.id().with(("row", chunk[0].id, per_row));
            let top = ui.cursor().top();
            if let Some(height) = ui.data(|d| d.get_temp::<f32>(known)) {
                let row = egui::Rect::from_x_y_ranges(ui.max_rect().x_range(), top..=top + height);
                if !ui.is_rect_visible(row) {
                    ui.columns(per_row, |columns| {
                        for (scope, ui) in chunk.iter().zip(columns.iter_mut()) {
                            title(ui, scope);
                        }
                    });
                    let left = row.bottom() - ui.cursor().top();
                    ui.allocate_space(egui::vec2(row.width(), left.max(0.0)));
                    continue;
                }
            }
            ui.columns(per_row, |columns| {
                for (scope, ui) in chunk.iter().zip(columns.iter_mut()) {
                    one(ui, model, timeline, scope, actions);
                }
            });
            ui.add_space(4.0);
            let height = ui.cursor().top() - top - ui.spacing().item_spacing.y;
            ui.data_mut(|d| d.insert_temp(known, height));
        }
    });
}

/// What stands in the bottom panel's place while the plots are in their window.
pub fn scopes_apart(ui: &mut Ui, model: &Model, panels: PanelState, actions: &mut Vec<Action>) {
    ui.horizontal(|ui| {
        ui.label(RichText::new(model.tr.tr("ui-plots-are-apart")).color(dim()));
        if ui.button(model.tr.tr("ui-plots-back")).clicked() {
            actions.push(Action::Panels(PanelState { apart: false, ..panels }));
        }
    });
}

fn title(ui: &mut Ui, scope: &Shown) {
    ui.label(RichText::new(&scope.title).strong());
}

fn one(ui: &mut Ui, model: &Model, timeline: Timeline, scope: &Shown, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    title(ui, scope);
    let cursors = model.math.cursors;
    // The cursor under the pointer since the last frame: a drag takes it along in place of the plot.
    let grip = ui.id().with(("cursor", scope.id));
    let held: Option<usize> = ui.data(|d| d.get_temp(grip)).filter(|_| cursors.is_some());
    // No legend over the traces: the lines below name each in its colour.
    let drawn = plot(scope.id)
        .height(150.0)
        .link_axis("scopes", [true, false])
        .link_cursor("scopes", [true, false])
        .x_axis_label(tr("ui-time"))
        .allow_drag(held.is_none())
        .show(ui, |plot| {
            let (seen, size) = (plot.plot_bounds(), plot.response().rect.size() * plot.ctx().pixels_per_point());
            // A quarter of a pixel, in the lines' own unit.
            let off = 0.25 * seen.height() / f64::from(size.y) / scope.scale;
            for line in &scope.lines {
                // Nothing finer than the line is wide shows, and along a dashed one less: each dash is a shape of its own.
                let (wide, off) = if line.reference { (3.0, 2.0 * off) } else { (1.5, off) };
                let count = f64::from(plot.response().rect.width()) / wide;
                let mut isolated = Vec::new();
                let original = model.scope_detail(line.of, [seen.min()[0], seen.max()[0]]);
                for segment in original.as_ref().unwrap_or(&line.trace).segments() {
                    if let &[[t, v]] = segment {
                        isolated.push([t, v * scope.scale]);
                        continue;
                    }
                    let mut points = columns(segment, [seen.min()[0], seen.max()[0]], count, off);
                    points.iter_mut().for_each(|p| p[1] *= scope.scale);
                    shapes(plot, &points, line.color);
                    let drawn = Line::new(line.name.clone(), points).color(line.color);
                    plot.line(if line.reference {
                        drawn.style(LineStyle::dashed_dense()).width(1.2)
                    } else {
                        drawn.width(1.8)
                    });
                }
                if !isolated.is_empty() {
                    plot.points(Points::new(line.name.clone(), isolated).color(line.color).radius(2.0));
                }
            }
            // Unnamed, so that it stays out of the legend.
            if let Some(time) = timeline.time {
                plot.vline(VLine::new("", time).color(chalk()).width(1.5));
            }
            let bounds = plot.plot_bounds();
            let top = bounds.max()[1] - 0.06 * bounds.height();
            for (time, name) in cursors.into_iter().flatten().zip(CURSORS) {
                plot.vline(VLine::new("", time).color(noted()).width(1.5));
                let at = egui_plot::PlotPoint::new(time, top);
                plot.text(egui_plot::Text::new("", at, RichText::new(name).strong()).color(ink(noted())));
            }
            plot.pointer_coordinate()
        });
    let response = &drawn.response;
    if let (Some(cursors), Some(held), true) = (cursors, held, response.dragged_by(egui::PointerButton::Primary)) {
        if let Some(at) = response.interact_pointer_pos() {
            let mut moved = cursors;
            moved[held] = drawn.transform.value_from_position(at).x;
            actions.push(Action::Cursors(Some(moved)));
        }
    } else {
        let near = |at: egui::Pos2| {
            let away = |time: f64| (drawn.transform.position_from_point(&[time, 0.0].into()).x - at.x).abs();
            let of = cursors?.map(away);
            let nearest = usize::from(of[1] < of[0]);
            (of[nearest] <= GRIP).then_some(nearest)
        };
        match response.hover_pos().and_then(near) {
            Some(near) => {
                ui.data_mut(|d| d.insert_temp(grip, near));
            }
            None => drop(ui.data_mut(|d| d.remove_temp::<usize>(grip))),
        }
    }
    if held.is_some() && response.contains_pointer() {
        ui.ctx().set_cursor_icon(CursorIcon::ResizeHorizontal);
    }
    if response.clicked()
        && let Some(at) = drawn.inner
    {
        actions.push(Action::Timeline(Timeline { time: Some(at.x), playing: false, ..timeline }));
    }
    let series = || {
        scope
            .lines
            .iter()
            .map(|line| {
                // A break marker keeps one clipboard column and one legend entry per line.
                let mut points = Vec::with_capacity(line.trace.points.len());
                for segment in line.trace.segments() {
                    if !points.is_empty() {
                        points.push([f64::NAN; 2]);
                    }
                    points.extend(segment.iter().map(|[t, v]| [*t, v * scope.scale]));
                }
                (line.name.clone(), points, false)
            })
            .collect()
    };
    save_menu_with(&drawn, model, &scope.title, &tr("ui-time"), series, actions, |ui, at, actions| {
        for (i, name) in CURSORS.into_iter().enumerate() {
            if ui.button(model.tr.tr_arg("ui-cursor-here", name)).clicked() {
                let mut moved = cursors.or_else(|| model.scopes_span().map(thirds)).unwrap_or([at; 2]);
                moved[i] = at;
                actions.push(Action::Cursors(Some(moved)));
                ui.close();
            }
        }
    });
    // What each actual trace did in the window, or at the cursors and between them.
    for line in scope.lines.iter().filter(|l| !l.reference) {
        let mut row = |values: &[(&str, Option<f64>)]| {
            ui.horizontal_wrapped(|ui| {
                ui.colored_label(ink(line.color), &line.name);
                for (key, value) in values {
                    let name = if key.starts_with("ui-") { tr(key) } else { key.to_string() };
                    ui.label(RichText::new(name).small().color(dim()));
                    let value = value.map_or("\u{2013}".to_string(), |v| number(v * scope.scale));
                    ui.label(RichText::new(value).small());
                }
                ui.label(RichText::new(&scope.unit).small().color(dim()));
            });
        };
        if cursors.is_some() {
            row(&figures(model, line));
        } else if let Some(s) = &line.trace.stats {
            let span = Some(s.max - s.min);
            row(&[
                ("ui-stat-min", Some(s.min)),
                ("ui-stat-max", Some(s.max)),
                ("ui-stat-span", span),
                ("ui-stat-rms", Some(s.rms)),
            ]);
        }
    }
}

/// What the cursors tell of a line: the key of each figure's name (or the name) and the figure itself, `None` while a
/// cursor is not among the samples.
fn figures(model: &Model, line: &Drawn) -> [(&'static str, Option<f64>); 9] {
    let of = model.math.measure(line.of);
    [
        ("A", of.map(|m| m.at[0])),
        ("B", of.map(|m| m.at[1])),
        ("ui-cursor-difference", of.map(|m| m.at[1] - m.at[0])),
        ("ui-cursor-slope", of.and_then(|m| m.slope)),
        ("ui-stat-min", of.map(|m| m.min)),
        ("ui-stat-max", of.map(|m| m.max)),
        ("ui-cursor-mean", of.map(|m| m.mean)),
        ("ui-stat-rms", of.map(|m| m.rms)),
        ("ui-cursor-integral", of.map(|m| m.integral)),
    ]
}

/// The two cursors' times, to type too, how far apart they are, and what they tell of every line to copy as a table.
fn cursor_row(ui: &mut Ui, model: &Model, cursors: [f64; 2], shown: &[Shown], actions: &mut Vec<Action>) {
    let tr = |key: &str| if key.starts_with("ui-") { model.tr.tr(key).to_string() } else { key.to_string() };
    ui.horizontal_wrapped(|ui| {
        for (i, name) in CURSORS.into_iter().enumerate() {
            let mut moved = cursors;
            ui.label(RichText::new(name).strong().color(ink(noted())));
            let field = drag(&mut moved[i]).speed(0.001).max_decimals(4).suffix(" s");
            if named(ui.add(field), &model.tr.tr_arg("ui-cursor-time", name)).changed() {
                actions.push(Action::Cursors(Some(moved)));
            }
        }
        let apart = cursors[1] - cursors[0];
        ui.label(model.tr.tr_arg("ui-cursor-apart", &number(apart)));
        if apart != 0.0 {
            ui.label(model.tr.tr_arg("ui-cursor-rate", &number(1.0 / apart.abs())));
        }
        copy_button(ui, model, "ui-copy-table", || {
            let mut rows = Vec::new();
            for (scope, line) in shown.iter().flat_map(|scope| scope.lines.iter().map(move |line| (scope, line))) {
                let figures = figures(model, line);
                if rows.is_empty() {
                    let head = ["ui-cursor-line", "ui-cursor-unit"].into_iter().chain(figures.map(|(key, _)| key));
                    rows.push(head.map(tr).collect());
                }
                let values = figures.map(|(_, v)| v.map_or(String::new(), |v| (v * scope.scale).to_string()));
                rows.push([vec![line.long.clone(), scope.unit.clone()], values.to_vec()].concat());
            }
            rows
        });
    });
}

/// A row for each formula: its name, its text, the signals to put in, and under it what is wrong with it, at its place.
fn fields(ui: &mut Ui, model: &Model, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let comma = tr("decimal-mark") == ",";
    let mut formulas = model.math.formulas.clone();
    let mut changed = false;
    let mut gone = None;
    let example = model.session.signals.get(1).map_or(String::new(), |signal| Formula::example(&signal.id));
    for (i, formula) in formulas.iter_mut().enumerate() {
        if formula.comma != comma {
            *formula = Formula { text: respelled(&formula.text, formula.comma), comma, name: formula.name.clone() };
        }
        ui.horizontal_wrapped(|ui| {
            let name = TextEdit::singleline(&mut formula.name).desired_width(110.0);
            changed |= named(ui.add(name), &tr("ui-formula-name")).changed();
            ui.label("=");
            let width = (ui.available_width() - 190.0).clamp(150.0, 560.0);
            let text = TextEdit::singleline(&mut formula.text).desired_width(width).hint_text(&example);
            changed |= named(ui.add(text), &tr("ui-formula-text")).changed();
            ui.menu_button(tr("ui-formula-put"), |ui| {
                ScrollArea::vertical().max_height(320.0).show(ui, |ui| {
                    ui.label(RichText::new(tr("ui-formula-functions")).small().color(dim()));
                    for name in FUNCTIONS {
                        let two = matches!(name, "min" | "max" | "mean");
                        if ui.button(if two { format!("{name}( ; )") } else { format!("{name}( )") }).clicked() {
                            formula.text += &if two { format!("{name}(; )") } else { format!("{name}()") };
                            changed = true;
                            ui.close();
                        }
                    }
                    ui.label(RichText::new(tr("ui-formula-signals")).small().color(dim()));
                    for signal in &model.session.signals {
                        let (owner, what) = (tr(&signal.owner_key), tr(&signal.quantity_key));
                        let shown = format!("{} [{}]", signal.id, signal.unit);
                        if ui.button(shown).on_hover_text(format!("{owner} · {what}")).clicked() {
                            formula.text += &signal.id;
                            changed = true;
                            ui.close();
                        }
                    }
                });
            });
            let remove = tr("ui-formula-remove");
            if named(ui.small_button("×"), &remove).on_hover_text(remove).clicked() {
                gone = Some(i);
            }
        });
        if let Err(fault) = formula.parse(&model.session.signals)
            && !formula.text.trim().is_empty()
        {
            let place = formula.text[..fault.at.start].chars().count() + 1;
            let what = model.tr.tr_arg(fault.key, &fault.detail);
            let said = format!("{} {}: {what}", sign(over_limit()), model.tr.tr_arg("formula-at", &place.to_string()));
            let font = egui::TextStyle::Body.resolve(ui.style());
            let plain = TextFormat::simple(font.clone(), dim());
            let red =
                TextFormat { underline: Stroke::new(2.0, over_limit()), ..TextFormat::simple(font, ink(over_limit())) };
            let mut job = LayoutJob::default();
            job.append(&formula.text[..fault.at.start], 0.0, plain.clone());
            // Past the end there is nothing to underline but a place.
            let bad = &formula.text[fault.at.clone()];
            job.append(if bad.is_empty() { "\u{a0}\u{a0}" } else { bad }, 0.0, red);
            job.append(&formula.text[fault.at.end..], 0.0, plain);
            ui.label(job);
            ui.colored_label(ink(over_limit()), said);
        }
    }
    if let Some(i) = gone {
        formulas.remove(i);
        changed = true;
    }
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("ui-formula-add")).clicked() {
            let free = (1..).map(|n| format!("F{n}")).find(|name| formulas.iter().all(|f| f.name != *name));
            formulas.push(Formula { name: free.unwrap_or_default(), text: String::new(), comma });
            changed = true;
        }
        ui.label(RichText::new(tr("ui-formula-help")).small().color(dim()));
    });
    if changed {
        actions.push(Action::Formulas(formulas));
    }
}
