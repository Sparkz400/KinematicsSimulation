//! The design tab: where the cycle's time goes and which change helps ("why?"), the best order and place of its task,
//! and a machine for a task. The simple mode shows the first and the last of them too. What they show comes from
//! `sim_app::design` and the jobs of `sim_app::search_views`.

use super::search_views::{outdated_mark, scale_color, view_button};
use super::*;
use egui_plot::MarkerShape;
use sim_app::design::{StandForm, TakeOver, TaskForm, designable};
use sim_app::search_views::ViewJob;
use sim_components::order::{Goal, Place};
use sim_components::synthesis::{Proposal, roles};
use sim_components::why;

/// How many single changes "why?" lists.
const LEVERS: usize = 8;

pub(super) fn tab(ui: &mut Ui, model: &Model, inputs: &mut Inputs, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    ui.strong(tr("ui-why"));
    ui.horizontal_wrapped(|ui| {
        view_button(ui, model, ViewJob::Why, actions);
        ui.weak(tr("ui-why-hint"));
    });
    answer(ui, model, LEVERS, actions);
    ui.separator();
    ui.strong(tr("ui-order"));
    ui.horizontal_wrapped(|ui| {
        view_button(ui, model, ViewJob::Order, actions);
        ui.weak(tr("ui-order-hint"));
    });
    order(ui, model, actions);
    ui.separator();
    ui.strong(tr("ui-place"));
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("ui-place-goal"));
        for (goal, key) in
            [(Goal::Cycle, "ui-place-cycle"), (Goal::Energy, "ui-place-energy"), (Goal::Reserve, "ui-place-reserve")]
        {
            ui.radio_value(&mut inputs.task.goal, goal, tr(key));
        }
        view_button(ui, model, ViewJob::Place, actions);
    });
    ui.weak(tr("ui-place-hint"));
    place(ui, model, actions);
    ui.separator();
    precision::views(ui, model, inputs, actions);
    ui.separator();
    ui.strong(tr("ui-stand"));
    ui.weak(tr("ui-stand-hint"));
    stand(ui, model, &mut inputs.stand, actions);
    ui.separator();
    ui.strong(tr("ui-design-task"));
    ui.weak(tr("ui-design-hint"));
    form(ui, model, &mut inputs.task, true);
    ui.horizontal_wrapped(|ui| {
        room_for_list(ui, 60.0);
        ui.label(tr("ui-search-supply"));
        ComboBox::from_id_salt("design-supply").selected_text(&inputs.supply).width(60.0).show_ui(ui, |ui| {
            for &supply in sim_components::catalog::supplies() {
                ui.selectable_value(&mut inputs.supply, supply.to_string(), supply);
            }
        });
        ui.label(tr("ui-search-series"));
        ui.add(TextEdit::singleline(&mut inputs.series).desired_width(80.0));
        ui.label(tr("ui-search-gearboxes"));
        ui.add(TextEdit::singleline(&mut inputs.gearboxes).desired_width(80.0));
    });
    run(ui, model, actions);
    proposals(ui, model, actions);
    ui.separator();
    ui.strong(tr("ui-line"));
    ui.weak(tr("ui-line-hint"));
    line(ui, model, inputs, actions);
}

/// A line file: its numbers, how many machines it needs, and its recording for the 3D view (`sim_app::line`).
fn line(ui: &mut Ui, model: &Model, inputs: &mut Inputs, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("ui-line-file"));
        ui.add(TextEdit::singleline(&mut inputs.line.file).desired_width(230.0));
    });
    let jobs =
        [(ViewJob::Line, "ui-line-run"), (ViewJob::LineSize, "ui-line-size"), (ViewJob::LineRecord, "ui-line-record")];
    ui.horizontal_wrapped(|ui| {
        for (kind, key) in jobs {
            if model.views.running(kind) {
                job_bar(ui, model, JobRef::View(kind), 100.0, actions);
            } else if ui.button(tr(key)).clicked() {
                actions.push(Action::RunView(kind));
            }
        }
        named(ui.add(drag(&mut inputs.line.seconds).range(1.0..=60.0).speed(0.5).suffix(" s")), &tr("ui-line-length"))
            .on_hover_text(tr("ui-line-seconds"));
    });
    if let Some(r) = &model.views.recorded {
        ui.horizontal_wrapped(|ui| {
            let mut shown = model.views.line_shown;
            if ui.checkbox(&mut shown, tr("ui-line-show")).changed() {
                actions.push(Action::ShowLine(shown));
            }
            let (mut time, mut playing) = (r.time, r.playing);
            ui.checkbox(&mut playing, tr("ui-line-play"));
            ui.add(slide(&mut time, 0.0..=r.length()).suffix(" s").fixed_decimals(2));
            if (time, playing) != (r.time, r.playing) {
                actions.push(Action::PlayLine(time, playing));
            }
        });
        for line in r.end.lock().unwrap_or_else(|e| e.into_inner()).sentences(&model.tr) {
            ui.add(Label::new(numbers::shown(&line)).wrap());
        }
    }
    if let Some(counted) = &model.views.line {
        for line in counted.found.sentences(&counted.line, &model.tr) {
            ui.add(Label::new(numbers::shown(&line)).wrap());
        }
    }
    if let Some(sized) = &model.views.line_size {
        let mut rows =
            vec![["machines", "spacing", "speed", "loss", "fits"].map(|k| tr(&format!("ui-line-{k}"))).to_vec()];
        rows.extend(sized.tried.iter().map(|t| {
            let percent = |l: sim_components::line::Estimate| {
                let [mean, low, high] = l.columns().map(|v| 100.0 * v);
                format!("{mean:.2} ({low:.2} – {high:.2})")
            };
            let fits = tr(match t.fits {
                Some(true) => "ui-line-fits-yes",
                Some(false) => "ui-line-fits-no",
                None => "ui-line-fits-open",
            });
            let loss = t.loss.map_or("–".into(), percent);
            vec![t.machines.to_string(), format!("{:.2}", t.spacing), format!("{:.2}", t.speed), loss, fits]
        }));
        table(ui, model, "line-size", &rows, None);
        for line in sim_components::line::sized(&sized.tried, &model.tr) {
            ui.add(Label::new(numbers::shown(&line)).wrap());
        }
        if let Some(file) = &sized.written {
            ui.label(model.tr.tr_arg("ui-line-written", file));
        }
    }
}

/// The button that starts the design search, or how far it is.
pub(super) fn run(ui: &mut Ui, model: &Model, actions: &mut Vec<Action>) {
    if !model.views.running(ViewJob::Design) {
        if ui.button(model.tr.tr("ui-design-run")).clicked() {
            actions.push(Action::RunView(ViewJob::Design));
        }
        return;
    }
    ui.horizontal(|ui| job_bar(ui, model, JobRef::View(ViewJob::Design), 180.0, actions));
    let seen = model.views.seen.lock().map_or(0, |seen| seen.len());
    ui.weak(model.tr.tr_arg("ui-design-seen", &seen.to_string()));
    if model.views.design_so_far {
        ui.add(Label::new(RichText::new(model.tr.tr("ui-design-so-far")).color(ink(measured()))).wrap());
    }
}

/// The answer of "why?": the sentences, and each of the first `most` changes with a button that makes it.
pub(super) fn answer(ui: &mut Ui, model: &Model, most: usize, actions: &mut Vec<Action>) {
    let Some((config, answer)) = &model.views.why else { return };
    outdated_mark(ui, model, config);
    for line in answer.sentences(&model.session.axes, 0, &model.tr) {
        // Where there are levers, their heading comes last but one and the sentence that each stands alone last.
        ui.add(Label::new(numbers::shown(&line)).wrap());
    }
    Grid::new("why-levers").num_columns(2).spacing(vec2(10.0, 5.0)).show(ui, |ui| {
        for (i, lever) in answer.levers.iter().take(most).enumerate() {
            let button = ui.small_button(model.tr.tr("ui-take-over")).on_hover_text(model.tr.tr("ui-take-over-hint"));
            if button.clicked() {
                actions.push(Action::TakeOver(TakeOver::Lever(i)));
            }
            let text = format!("{}: {}", lever.what(&model.tr), lever.brings(&answer.base, &model.tr));
            ui.add(Label::new(text).wrap());
            ui.end_row();
        }
    });
}

fn order(ui: &mut Ui, model: &Model, actions: &mut Vec<Action>) {
    let Some((config, found)) = &model.views.order else { return };
    let tr = |key: &str| model.tr.tr(key).to_string();
    outdated_mark(ui, model, config);
    let jobs: Vec<String> = found.order.iter().map(|job| (job + 1).to_string()).collect();
    ui.label(model.tr.tr_arg("ui-order-found", &jobs.join(" → ")));
    ui.label(
        model.tr.tr_arg("ui-order-time", &numbers::shown(&format!("{:.3} s → {:.3} s", found.before, found.after))),
    );
    ui.weak(tr(if found.proven { "ui-order-proven" } else { "ui-order-tried" }));
    if found.config != *config && ui.button(tr("ui-take-over")).on_hover_text(tr("ui-take-over-hint")).clicked() {
        actions.push(Action::TakeOver(TakeOver::Order));
    }
}

/// What a place is worth at the goal, least best, by the rigid machine; `None` where the task cannot be reached there.
fn worth(place: &Place, goal: Goal) -> Option<f64> {
    let screen = place.screen.as_ref().ok()?;
    Some(match goal {
        Goal::Cycle => screen.time,
        Goal::Energy => screen.work,
        Goal::Reserve => screen.strain(),
    })
}

fn place(ui: &mut Ui, model: &Model, actions: &mut Vec<Action>) {
    let Some((config, found)) = &model.views.place else { return };
    let tr = |key: &str| model.tr.tr(key).to_string();
    outdated_mark(ui, model, config);
    let best = &found.places[found.best];
    let [x, y, z] = best.shift.map(|v| v * 1e3);
    let moved = format!("{x:.0}, {y:.0}, {z:.0} mm; {:.0}°", best.turn.to_degrees());
    ui.label(model.tr.tr_arg("ui-place-best", &moved));
    for (key, run) in [("ui-place-before", &found.places[0].run), ("ui-place-after", &best.run)] {
        if let Some(run) = run {
            ui.label(model.tr.tr_arg(key, &numbers::shown(&run.text(&model.tr))));
        }
    }
    if found.best != 0 && ui.button(tr("ui-take-over")).on_hover_text(tr("ui-take-over-hint")).clicked() {
        actions.push(Action::TakeOver(TakeOver::Place));
    }
    // The map: over the two directions with the most places, each spot its best height and turn.
    let count = |k: usize| {
        let mut values: Vec<f64> = found.places.iter().map(|p| p.shift[k]).collect();
        values.sort_by(f64::total_cmp);
        values.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        values.len()
    };
    let mut directions = [0, 1, 2];
    directions.sort_by_key(|k| std::cmp::Reverse(count(*k)));
    let [a, b, _] = directions;
    let (a, b) = (a.min(b), a.max(b));
    let goal = model.inputs.task.goal;
    let mut spots: Vec<([f64; 2], Option<f64>)> = Vec::new();
    for p in &found.places {
        let (at, value) = ([p.shift[a] * 1e3, p.shift[b] * 1e3], worth(p, goal));
        match spots.iter_mut().find(|(s, _)| (s[0] - at[0]).abs() + (s[1] - at[1]).abs() < 1e-6) {
            Some((_, kept)) => *kept = [*kept, value].into_iter().flatten().min_by(f64::total_cmp),
            None => spots.push((at, value)),
        }
    }
    let values = || spots.iter().filter_map(|s| s.1);
    let (low, high) = (values().fold(f64::INFINITY, f64::min), values().fold(f64::NEG_INFINITY, f64::max));
    let name = |k: usize| format!("{} [mm]", ["x", "y", "z"][k]);
    plot("place-map").height(220.0).x_axis_label(name(a)).y_axis_label(name(b)).show(ui, |plot| {
        for (at, value) in &spots {
            let color = match value {
                Some(v) => scale_color(if high > low { (v - low) / (high - low) } else { 0.5 }),
                None => dim().gamma_multiply(0.4),
            };
            plot.points(Points::new("", vec![*at]).color(color).shape(MarkerShape::Square).radius(6.0));
        }
        let at = |p: &Place| vec![[p.shift[a] * 1e3, p.shift[b] * 1e3]];
        let mark = |name: String, p: &Place, color| {
            Points::new(name, at(p)).color(color).shape(MarkerShape::Cross).radius(8.0)
        };
        plot.points(mark(tr("ui-place-now"), &found.places[0], chalk()));
        plot.points(mark(tr("ui-place-there"), best, passing()));
    });
    key_row(ui, &[(tr("ui-place-now"), chalk(), false), (tr("ui-place-there"), passing(), false)]);
    if low.is_finite() {
        let unit = match goal {
            Goal::Cycle => "s",
            Goal::Energy => "J",
            Goal::Reserve => "",
        };
        scale_bar(ui, &format!("{} {unit}", short(low)), &format!("{} {unit}", short(high)), trail_color);
    }
}

/// The table to put under the machine, the profiles that would do for it or for the machine's beam, each to be taken over.
fn stand(ui: &mut Ui, model: &Model, form: &mut StandForm, actions: &mut Vec<Action>) {
    /// How many of the profiles that keep the limits are listed, the lightest first.
    const LISTED: usize = 10;
    let tr = |key: &str| model.tr.tr(key).to_string();
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("ui-stand-size"));
        for (axis, value) in ["x", "y", "z"].into_iter().zip(&mut form.size) {
            let mut mm = *value * 1e3;
            if ui.add(drag(&mut mm).speed(5.0).range(50.0..=1e4).prefix(format!("{axis} "))).changed() {
                *value = mm * 1e-3;
            }
        }
    });
    ui.horizontal_wrapped(|ui| {
        let name = ui.label(tr("ui-stand-profile"));
        ui.add(TextEdit::singleline(&mut form.profile).desired_width(110.0)).labelled_by(name.id);
        let names = || sim_components::catalog::profiles().iter().map(|p| p.name.to_string()).collect();
        catalogue_list(ui, model, "stand-profile", &mut form.profile, names);
        if ui.button(tr("ui-stand-put")).on_hover_text(tr("ui-stand-put-hint")).clicked() {
            actions.push(Action::TakeOver(TakeOver::Stand));
        }
    });
    let has_stand = sim_components::stand::given(&model.config);
    let has_beam = model.config.get("beam.bending_stiffness_nm2").is_ok();
    if has_stand {
        ui.horizontal_wrapped(|ui| {
            ui.label(tr("ui-stand-least-hz"));
            ui.add(drag(&mut form.least_hz).speed(0.5).range(1.0..=500.0).suffix(" Hz"));
            view_button(ui, model, ViewJob::StandProfiles, actions);
        });
    }
    if has_beam {
        ui.horizontal_wrapped(|ui| {
            ui.label(tr("ui-stand-most-deflection"));
            let mut um = form.most_deflection_m * 1e6;
            if ui.add(drag(&mut um).speed(1.0).range(1.0..=1e4).suffix(" µm")).changed() {
                form.most_deflection_m = um * 1e-6;
            }
            view_button(ui, model, ViewJob::BeamProfiles, actions);
        });
    }
    let Some((config, beam, found)) = &model.views.profiles else { return };
    outdated_mark(ui, model, config);
    if !found.iter().any(|c| c.ok) {
        ui.colored_label(ink(noted()), tr("ui-stand-none"));
        return;
    }
    let figure = if *beam { "ui-stand-deflection" } else { "ui-stand-hz" };
    let heads = ["ui-stand-profile", "ui-design-weight", figure, "ui-stand-stress"];
    let cells = |c: &sim_components::stand::Choice| {
        let bends = match (c.hz, c.deflection) {
            (_, Some(m)) => format!("{:.0} µm", m * 1e6),
            (Some(hz), None) => format!("{hz:.1} Hz"),
            (None, None) => String::new(),
        };
        vec![c.name.clone(), format!("{:.1}", c.weight), bends, format!("{:.1} MPa", c.stress * 1e-6)]
    };
    let listed = || found.iter().enumerate().filter(|(_, c)| c.ok).take(LISTED);
    copy_button(ui, model, "ui-copy-table", || {
        std::iter::once(heads.map(tr).to_vec()).chain(listed().map(|(_, c)| cells(c))).collect()
    });
    Grid::new("stand-profiles").num_columns(5).striped(true).show(ui, |ui| {
        for key in heads {
            ui.label(RichText::new(tr(key)).color(dim()));
        }
        ui.end_row();
        for (i, c) in listed() {
            ui.label(&c.name);
            cells(c)[1..].iter().for_each(|cell| drop(ui.label(numbers::shown(cell))));
            let take = ui.push_id(("profile", i), |ui| ui.small_button(tr("ui-take-over"))).inner;
            if take.on_hover_text(tr("ui-take-over-hint")).clicked() {
                actions.push(Action::TakeOver(TakeOver::Profile(i)));
            }
            ui.end_row();
        }
    });
}

/// The task as fields; `all` with those only the expert's tab has.
pub(super) fn form(ui: &mut Ui, model: &Model, task: &mut TaskForm, all: bool) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let point = |ui: &mut Ui, key: &str, values: &mut [f64; 3], least: f64| {
        ui.label(tr(key));
        ui.horizontal(|ui| {
            for (axis, value) in ["x", "y", "z"].into_iter().zip(values) {
                // Shown and typed in mm.
                let mut mm = *value * 1e3;
                let drag = drag(&mut mm).speed(1.0).range(least..=1e4).max_decimals(1);
                let field = ui.add(drag.prefix(format!("{axis} ")));
                if field.on_hover_text(format!("{} [mm]", tr(key))).changed() {
                    *value = mm * 1e-3;
                }
            }
        });
        ui.end_row();
    };
    let from_file = all && !task.file.trim().is_empty();
    ui.add_enabled_ui(!from_file, |ui| {
        Grid::new("design-task").num_columns(2).spacing(vec2(10.0, 5.0)).show(ui, |ui| {
            point(ui, "ui-design-pick", &mut task.pick, -1e4);
            point(ui, "ui-design-place", &mut task.place, -1e4);
            let mut number = |key: &str, value: &mut f64, scale: f64, (low, high): (f64, f64), speed: f64| {
                ui.label(tr(key)).on_hover_text(tr(&format!("{key}-hint")));
                let mut shown = *value * scale;
                let field = ui.add(drag(&mut shown).speed(speed).range(low..=high).max_decimals(3));
                if field.on_hover_text(tr(&format!("{key}-hint"))).changed() {
                    *value = shown / scale;
                }
                ui.end_row();
            };
            number("ui-design-payload", &mut task.payload_kg, 1.0, (0.0, 1e3), 0.05);
            number("ui-design-rate", &mut task.per_min, 1.0, (0.1, 1e3), 1.0);
            number("ui-design-pick-turn", &mut task.pick_deg, 1.0, (-360.0, 360.0), 1.0);
            number("ui-design-place-turn", &mut task.place_deg, 1.0, (-360.0, 360.0), 1.0);
            number("ui-design-lift", &mut task.lift_m, 1e3, (0.0, 1e4), 1.0);
            number("ui-design-dwell", &mut task.dwell_s, 1.0, (0.0, 100.0), 0.005);
            if all {
                number("ui-design-accuracy", &mut task.accuracy_m, 1e3, (0.0, 100.0), 0.01);
            }
            let mut within = task.room.is_some();
            ui.checkbox(&mut within, tr("ui-design-room")).on_hover_text(tr("ui-design-room-hint"));
            ui.end_row();
            if within != task.room.is_some() {
                let (pick, place) = (task.pick, task.place);
                // To start from: a room of 1.5 m around the task.
                let middle = std::array::from_fn(|k| (pick[k] + place[k]) / 2.0 + if k == 2 { 0.5 } else { 0.0 });
                task.room = within.then_some([middle, [1.5; 3]]);
            }
            if let Some([centre, size]) = &mut task.room {
                point(ui, "ui-design-room-centre", centre, -1e4);
                point(ui, "ui-design-room-size", size, 1.0);
            }
        });
    });
    if !all {
        return;
    }
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("ui-design-file")).on_hover_text(tr("ui-design-file-hint"));
        ui.add(TextEdit::singleline(&mut task.file).desired_width(200.0)).on_hover_text(tr("ui-design-file-hint"));
    });
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("ui-design-machines"));
        let every: Vec<&'static str> = designable().map(|m| m.id).collect();
        for m in designable() {
            // None chosen stands for all.
            let mut on = task.machines.is_empty() || task.machines.contains(&m.id);
            if ui.checkbox(&mut on, tr(m.key)).changed() {
                let mut ids = if task.machines.is_empty() { every.clone() } else { task.machines.clone() };
                ids.retain(|id| *id != m.id);
                if on {
                    ids.push(m.id);
                }
                task.machines = if ids.len() == every.len() { Vec::new() } else { ids };
            }
        }
    });
    ui.checkbox(&mut task.thorough, tr("ui-design-thorough")).on_hover_text(tr("ui-design-thorough-hint"));
}

/// What the design search found: the three proposals, each to be opened as a machine, cost against time, and the notes;
/// or what comes nearest where nothing does the task.
pub(super) fn proposals(ui: &mut Ui, model: &Model, actions: &mut Vec<Action>) {
    let Some(designed) = &model.views.design else { return };
    let tr = |key: &str| model.tr.tr(key).to_string();
    let found = &designed.found;
    let keys = roles(found.priced);
    let mut shown: Vec<(String, usize)> = Vec::new();
    for (i, key) in found.proposals.iter().flatten().zip(keys) {
        // One that is best at two things is one card.
        match shown.iter_mut().find(|(_, k)| k == i) {
            Some((name, _)) => *name = format!("{name}, {}", tr(key)),
            None => shown.push((tr(key), *i)),
        }
    }
    if found.proposals.is_none() {
        ui.colored_label(ink(noted()), tr("design-none"));
        shown = found.near.iter().map(|i| (String::new(), *i)).collect();
    }
    for (name, i) in &shown {
        card(ui, model, name, *i, &found.all[*i], actions);
    }
    if found.front.len() > 1 {
        let at = |i: &usize| [found.all[*i].standing.duration, found.all[*i].cost()];
        let others: Vec<_> =
            (0..found.all.len()).filter(|i| found.all[*i].meets(&designed.task)).map(|i| at(&i)).collect();
        let cost = tr(if found.priced { "ui-design-price" } else { "ui-design-weight" });
        plot("design-front").height(200.0).x_axis_label(tr("ui-analysis-cycle-time")).y_axis_label(cost).show(
            ui,
            |plot| {
                plot.points(Points::new(tr("ui-design-tried"), others).color(dim()).radius(2.0));
                let front: Vec<[f64; 2]> = found.front.iter().map(at).collect();
                plot.points(Points::new(tr("ui-design-front"), front).color(colours()[0]).radius(4.0));
                for (k, (name, i)) in shown.iter().enumerate() {
                    let mark = Points::new(name.clone(), vec![at(i)]).shape(MarkerShape::Diamond).radius(6.0);
                    plot.points(mark.color(colours()[(k + 1) % colours().len()]));
                }
            },
        );
        let mut keys = vec![(tr("ui-design-tried"), dim(), false), (tr("ui-design-front"), colours()[0], false)];
        keys.extend(
            shown.iter().enumerate().map(|(k, (n, _))| (n.clone(), colours()[(k + 1) % colours().len()], false)),
        );
        key_row(ui, &keys);
    }
    for note in found.notes(&model.tr) {
        ui.add(Label::new(RichText::new(note).color(dim())).wrap());
    }
}

/// A proposal's card: its machine and dimensions, its parts, how it does, and the button that opens it.
fn card(ui: &mut Ui, model: &Model, name: &str, i: usize, p: &Proposal, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let machine = MACHINES.iter().find(|m| m.id == p.machine).map_or(String::new(), |m| tr(m.key));
    let frame = Frame::new().fill(inset()).stroke(Stroke::new(1.0, machined())).corner_radius(5).inner_margin(10);
    frame.show(ui, |ui| {
        ui.set_width(ui.available_width());
        let title = if name.is_empty() { machine } else { format!("{name}: {machine}") };
        ui.add(Label::new(RichText::new(title).size(sized(15.0)).strong()).wrap());
        ui.push_id(("proposal", i), |ui| {
            Grid::new("sizes").num_columns(2).spacing(vec2(12.0, 2.0)).show(ui, |ui| {
                let mut row = |name: String, value: String| {
                    ui.label(RichText::new(name).color(dim()));
                    ui.add(Label::new(value).wrap());
                    ui.end_row();
                };
                for (key, v) in &p.sizes {
                    row(why::value_name(key, &model.tr), numbers::shown(&format!("{v:.3}")));
                }
                // The parts list: each with how many.
                for (part, count) in &p.parts {
                    row(tr("ui-design-part"), format!("{count} × {part}"));
                }
                row(tr("ui-design-weight"), numbers::shown(&format!("{:.1}", p.weight)));
                if let Some(price) = p.price {
                    row(tr("ui-design-price"), numbers::shown(&format!("{price:.2}")));
                }
                let from =
                    p.placed.origin.iter().map(|v| numbers::shown(&format!("{v:.3}"))).collect::<Vec<_>>().join(", ");
                row(tr("ui-design-stands"), format!("{from}; {:.0}°", p.placed.turn.to_degrees()));
            });
        });
        ui.add(Label::new(p.standing.text(&model.tr)).wrap());
        if !p.standing.passes() {
            let fails = sim_components::report::check_labels(&p.standing.fails.join(", "), false, &model.tr);
            ui.add(Label::new(RichText::new(model.tr.tr_arg("why-fails", &fails)).color(ink(over_limit()))).wrap());
        } else if name.is_empty() {
            ui.colored_label(ink(noted()), tr("design-too-slow"));
        }
        if let Some(bands) = p.bands.as_ref().filter(|b| !b.is_empty()) {
            let checks = sim_components::report::check_labels(&bands.join(", "), false, &model.tr);
            ui.add(Label::new(RichText::new(model.tr.tr_arg("design-bands", &checks)).color(ink(noted()))).wrap());
        }
        if ui.button(tr("ui-design-open")).on_hover_text(tr("ui-design-open-hint")).clicked() {
            actions.push(Action::TakeOver(TakeOver::Proposal(i)));
        }
    });
    ui.add_space(4.0);
}
