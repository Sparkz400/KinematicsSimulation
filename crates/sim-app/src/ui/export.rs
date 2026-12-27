//! The "Picture or video" dialog: what of the 3D view goes into a file, how large and how smooth (`crate::shoot`).

use super::*;
use crate::shoot::{Ending, Form, Kind, LARGEST, Shooting};
use sim_app::film::Timing;

/// What the user does with it.
#[derive(Debug, Clone, PartialEq)]
pub enum Export {
    Form(Form),
    /// Asks for the file and makes it.
    Start,
    Cancel,
    /// Asks where ffmpeg is.
    Ffmpeg,
}

/// The usual sizes, by the names people know them by.
const SIZES: [(&str, [u32; 2]); 4] = [
    ("ui-export-size-full-hd", [1920, 1080]),
    ("ui-export-size-wqhd", [2560, 1440]),
    ("ui-export-size-4k", [3840, 2160]),
    ("ui-export-size-8k", [7680, 4320]),
];

/// The dialog, open over everything else. `aspect` is the view's width for its height, `whole` how long the machine's motion
/// takes, where it has one.
pub fn window(
    ctx: &egui::Context,
    model: &Model,
    panels: PanelState,
    shooting: &Shooting,
    (aspect, whole): (f32, Option<f64>),
    actions: &mut Vec<Action>,
) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let mut form = shooting.form.clone();
    let mut close = false;
    let shown = egui::Modal::new("export".into()).show(ctx, |ui| {
        ui.set_width((0.9 * ui.ctx().content_rect().width()).min(560.0));
        ui.heading(tr("ui-export-title"));
        let height = 0.75 * ui.ctx().content_rect().height();
        ScrollArea::vertical().max_height(height).show(ui, |ui| {
            for (kind, key) in [
                (Kind::Picture, "ui-export-picture"),
                (Kind::Traced, "ui-export-traced"),
                (Kind::Film, "ui-export-film"),
            ] {
                ui.radio_value(&mut form.kind, kind, tr(key)).on_hover_text(tr(&format!("{key}-hint")));
            }
            ui.separator();
            size(ui, model, &mut form, aspect);
            ui.horizontal_wrapped(|ui| {
                ui.add_enabled(form.kind != Kind::Traced, Checkbox::new(&mut form.marks, tr("ui-export-marks")))
                    .on_hover_text(tr("ui-export-marks-hint"))
                    .on_disabled_hover_text(tr("ui-export-marks-traced"));
                // A film file has no transparency; numbered pictures have.
                let clear = form.kind != Kind::Film || form.ending == Ending::Png;
                ui.add_enabled(clear, Checkbox::new(&mut form.clear, tr("ui-export-clear")))
                    .on_hover_text(tr("ui-export-clear-hint"))
                    .on_disabled_hover_text(tr("ui-export-clear-film"));
                if form.kind != Kind::Film {
                    ui.checkbox(&mut form.lens, tr("ui-export-lens")).on_hover_text(tr("ui-export-lens-hint"));
                }
            });
            match form.kind {
                Kind::Picture => {}
                Kind::Traced => {
                    ui.horizontal(|ui| {
                        ui.label(tr("ui-export-paths"));
                        let slider = slide(&mut form.paths, 16..=4096).logarithmic(true);
                        named(ui.add(slider), &tr("ui-export-paths")).on_hover_text(tr("ui-export-paths-hint"));
                    });
                }
                Kind::Film => film(ui, model, &mut form, shooting, whole, actions),
            }
        });
        ui.separator();
        ui.horizontal_wrapped(|ui| {
            if shooting.progress().is_some() {
                progress(ui, model, shooting, actions);
            } else {
                let encoder = form.kind != Kind::Film || form.ending == Ending::Png || shooting.ffmpeg.is_some();
                let start = ui.add_enabled(encoder, egui::Button::new(tr("ui-export-start")));
                if start.on_disabled_hover_text(tr("ui-film-no-ffmpeg")).clicked() {
                    actions.push(Action::Shoot(Export::Start));
                }
            }
            close |= ui.button(tr("ui-close")).clicked();
        });
    });
    if form != shooting.form {
        actions.push(Action::Shoot(Export::Form(form)));
    }
    if close || shown.should_close() {
        actions.push(Action::Panels(PanelState { over: None, ..panels }));
    }
}

fn size(ui: &mut Ui, model: &Model, form: &mut Form, aspect: f32) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("ui-export-size"));
        for (name, size) in SIZES {
            ui.selectable_value(&mut form.size, size, tr(name));
        }
        ui.selectable_value(&mut form.size, crate::shoot::as_the_view(aspect, 3840), tr("ui-export-size-view"))
            .on_hover_text(tr("ui-export-size-view-hint"));
    });
    ui.horizontal(|ui| {
        for (side, key) in form.size.iter_mut().zip(["ui-export-width", "ui-export-height"]) {
            ui.label(tr(key));
            named(ui.add(drag(side).range(16..=LARGEST).speed(4.0)), &tr(key));
        }
        ui.label(tr("ui-export-pixels"));
    });
}

fn film(
    ui: &mut Ui,
    model: &Model,
    form: &mut Form,
    shooting: &Shooting,
    whole: Option<f64>,
    actions: &mut Vec<Action>,
) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let Timing { start, length, speed, fps, samples, open } = &mut form.timing;
    let row = |ui: &mut Ui, key: &str, field: DragValue| {
        let name = ui.label(tr(key)).id;
        named(ui.add(field), &tr(key)).labelled_by(name).on_hover_text(tr(&format!("{key}-hint")));
        ui.end_row();
    };
    let s = format!(" {}", tr("unit-s"));
    Grid::new("export-film").num_columns(2).show(ui, |ui| {
        row(ui, "ui-export-from", drag(start).range(0.0..=1e4).speed(0.01).suffix(&s));
        ui.label(tr("ui-export-length"));
        ui.horizontal(|ui| {
            let field = drag(length).range(0.01..=1e4).speed(0.01).suffix(&s);
            named(ui.add(field), &tr("ui-export-length")).on_hover_text(tr("ui-export-length-hint"));
            if let Some(whole) = whole
                && ui.button(tr("ui-export-whole")).on_hover_text(tr("ui-export-whole-hint")).clicked()
            {
                (*start, *length) = (0.0, whole);
            }
        });
        ui.end_row();
        let mut percent = *speed * 100.0;
        row(ui, "ui-export-speed", drag(&mut percent).range(0.1..=1000.0).speed(1.0).suffix(" %"));
        *speed = percent / 100.0;
        ui.label(tr("ui-export-fps"));
        ui.horizontal(|ui| {
            for rate in [24, 30, 50, 60] {
                ui.selectable_value(fps, rate, rate.to_string());
            }
        });
        ui.end_row();
        row(ui, "ui-export-samples", drag(samples).range(1..=256).speed(0.2));
        let mut percent = *open * 100.0;
        row(ui, "ui-export-open", drag(&mut percent).range(0.0..=100.0).speed(1.0).suffix(" %"));
        *open = percent / 100.0;
        ui.label(tr("ui-export-file"));
        ui.horizontal(|ui| {
            for (ending, name) in [(Ending::Mp4, "ui-export-mp4"), (Ending::Webm, "ui-export-webm")] {
                ui.selectable_value(&mut form.ending, ending, tr(name));
            }
            ui.selectable_value(&mut form.ending, Ending::Png, tr("ui-export-pictures"))
                .on_hover_text(tr("ui-export-pictures-hint"));
        });
        ui.end_row();
    });
    let frames = form.timing.frames();
    let lasts = numbers::shown(&format!("{:.1}", frames as f64 / f64::from(form.timing.fps)));
    ui.weak(format!(
        "{}, {}",
        model.tr.tr_arg("ui-export-frames", &frames.to_string()),
        model.tr.tr_arg("ui-export-lasts", &lasts)
    ));
    if form.ending != Ending::Png {
        ui.horizontal_wrapped(|ui| {
            match &shooting.ffmpeg {
                Some(at) => drop(ui.weak(at.display().to_string())),
                None => drop(ui.label(RichText::new(tr("ui-film-no-ffmpeg")).color(ink(noted())))),
            }
            if ui.button(tr("ui-export-ffmpeg")).on_hover_text(tr("ui-export-ffmpeg-hint")).clicked() {
                actions.push(Action::Shoot(Export::Ffmpeg));
            }
        });
    }
}

/// How far the picture or film on its way is, and the button that stops it.
pub fn progress(ui: &mut Ui, model: &Model, shooting: &Shooting, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let Some((done, total)) = shooting.progress() else { return };
    ui.spinner();
    if shooting.stopping() {
        ui.label(tr("ui-export-stopping"));
        return;
    }
    if total == 0 {
        ui.label(tr("ui-export-ready"));
    } else {
        let share = done as f32 / total as f32;
        ui.add(egui::ProgressBar::new(share).desired_width(140.0).text(format!("{:.0} %", share * 100.0)));
    }
    if ui.button(tr("ui-job-cancel")).clicked() {
        actions.push(Action::Shoot(Export::Cancel));
    }
}
