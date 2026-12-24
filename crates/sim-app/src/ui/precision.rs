//! What the tool's error is made of, a bar per cause (`sim_components::error_budget`), and a cycle's error learnt away over
//! its passes (`sim_components::learn`). In the design tab.

use super::search_views::{outdated_mark, view_button};
use super::*;
use egui::{Sense, pos2};
use sim_app::search_views::ViewJob;
use sim_components::learn::{HIGHEST_CUTOFF_HZ, LOWEST_CUTOFF_HZ, SAFE, Source};

pub(super) fn views(ui: &mut Ui, model: &Model, inputs: &mut Inputs, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    ui.strong(tr("ui-error-budget"));
    ui.horizontal_wrapped(|ui| {
        view_button(ui, model, ViewJob::ErrorBudget, actions);
        ui.weak(tr("ui-error-budget-hint"));
    });
    budget(ui, model);
    ui.separator();
    ui.strong(tr("ui-learn"));
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("ui-learn-from"));
        for source in Source::ALL {
            let key = format!("ui-learn-{}", source.name());
            ui.radio_value(&mut inputs.learn.source, source, tr(&key)).on_hover_text(tr(source.key()));
        }
    });
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("ui-learn-gain"));
        ui.add(drag(&mut inputs.learn.gain).range(0.05..=3.0).speed(0.01));
        ui.label(tr("ui-learn-cutoff"));
        ui.add(drag(&mut inputs.learn.cutoff_hz).range(LOWEST_CUTOFF_HZ..=HIGHEST_CUTOFF_HZ).speed(1.0).suffix(" Hz"));
        ui.label(tr("ui-learn-passes"));
        ui.add(drag(&mut inputs.learn.passes).range(1..=50));
        view_button(ui, model, ViewJob::Learn, actions);
    });
    ui.weak(tr("ui-learn-hint"));
    learned(ui, model);
}

/// Per moment a row per cause: its name, its bar from the middle to the side of its sign, the figure, the second way, and
/// what changing one value brings.
fn budget(ui: &mut Ui, model: &Model) {
    let Some((config, found)) = &model.views.error_budget else { return };
    let tr = |key: &str| model.tr.tr(key).to_string();
    outdated_mark(ui, model, config);
    let (unit, per) = found.unit();
    for m in &found.moments {
        ui.label(numbers::shown(&format!("{}: {:.2} {unit} ({:.3} s)", tr(m.key), per * m.total, m.time)));
        let most = m
            .bars
            .iter()
            .chain(&m.random)
            .chain(&m.geometry)
            .map(|b| b.value.abs())
            .fold(m.rest.abs(), f64::max)
            .max(1e-12);
        let row = |ui: &mut Ui, name: String, value: f64, signed: bool, calculated: Option<f64>, lever: String| {
            ui.label(name);
            let (rect, _) = ui.allocate_exact_size(vec2(90.0, 12.0), Sense::hover());
            let (middle, half) = (rect.center().x, 0.5 * rect.width() * (value / most) as f32);
            ui.painter().vline(middle, rect.y_range(), (1.0, dim()));
            let color = ink(if signed { measured() } else { noted() });
            let bar =
                egui::Rect::from_two_pos(pos2(middle, rect.top() + 1.0), pos2(middle + half, rect.bottom() - 1.0));
            ui.painter().rect_filled(bar, 1.0, color);
            ui.label(if signed {
                numbers::shown(&format!("{:+.2}", per * value))
            } else {
                numbers::shown(&format!("±{:.2}", per * value))
            });
            ui.weak(calculated.map_or(String::new(), |c| numbers::shown(&format!("{:+.2}", per * c))))
                .on_hover_text(model.tr.tr("error-calculated-hint"));
            ui.weak(lever);
            ui.end_row();
        };
        egui::ScrollArea::horizontal().id_salt(m.key).show(ui, |ui| {
            Grid::new(m.key).num_columns(5).spacing(vec2(8.0, 3.0)).show(ui, |ui| {
                for head in ["ui-error-cause", "", "ui-error-share", "ui-error-calculated", "ui-error-lever"] {
                    let text = if head.is_empty() { String::new() } else { tr(head) };
                    ui.weak(if head == "ui-error-share" { format!("{text} [{unit}]") } else { text });
                }
                ui.end_row();
                for (b, signed) in
                    m.bars.iter().map(|b| (b, true)).chain(m.random.iter().chain(&m.geometry).map(|b| (b, false)))
                {
                    let lever = b.lever.as_ref().map_or(String::new(), |l| found.lever_text(l, &model.tr));
                    row(ui, tr(b.cause), b.value, signed, b.calculated, lever);
                }
                row(ui, tr("error-rest"), m.rest, true, None, String::new());
            });
        });
    }
}

/// The error after each pass read from the source and at the tool, on a logarithmic axis, what a pass leaves per frequency,
/// and the sentences with the checks.
fn learned(ui: &mut Ui, model: &Model) {
    let Some((config, found, verdicts)) = &model.views.learned else { return };
    let tr = |key: &str| model.tr.tr(key).to_string();
    outdated_mark(ui, model, config);
    for line in found.sentences(verdicts, &model.tr) {
        ui.add(Label::new(numbers::shown(&line)).wrap());
    }
    let unit = if found.angle { "µrad" } else { "µm" };
    let source = found.settings.source;
    let of = |s: usize| -> Vec<[f64; 2]> {
        found.passes.iter().enumerate().map(|(i, p)| [i as f64, (1e6 * p.rms[s]).max(1e-6).log10()]).collect()
    };
    let shown = [(Source::Tool, "ui-learn-tool"), (source, "ui-learn-source-line")];
    plot("learn-passes")
        .height(150.0)
        .x_axis_label(tr("ui-learn-pass"))
        .y_axis_label(format!("RMS [{unit}]"))
        .y_axis_formatter(|mark, _| numbers::shown(&format!("{:.3}", 10f64.powf(mark.value))))
        .legend(egui_plot::Legend::default())
        .show(ui, |plot| {
            for (i, (s, key)) in shown.iter().enumerate() {
                if i == 0 || *s != Source::Tool {
                    let (points, color) = (of(*s as usize), ink([noted(), measured()][i]));
                    shapes(plot, &points, color);
                    plot.line(Line::new(tr(key), points).color(color));
                }
            }
        });
    let factor: Vec<[f64; 2]> = found.factor.iter().map(|(hz, f)| [*hz, *f]).collect();
    plot("learn-factor")
        .height(130.0)
        .x_axis_label("Hz")
        .y_axis_label(tr("ui-learn-factor"))
        .include_y(0.0)
        .include_y(1.0)
        .show(ui, |plot| {
            plot.line(Line::new("", factor).color(ink(measured())));
            plot.hline(HLine::new("", SAFE).color(ink(noted())).style(LineStyle::dashed_dense()));
        });
}
