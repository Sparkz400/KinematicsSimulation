//! What is for looking into the machine, among the 3D view's controls: the section, the measuring, which parts are shown,
//! the places the tool reaches; and what the view's colours stand for, wherever it draws any.

use super::*;
use crate::cad_files::CadPick;
use crate::field::Field;
use crate::measure::{Anchor, Angle, Between, Measure, Reading};
use crate::section::Section;
use crate::shown::{Key, Shown};
use bevy::math::Vec3;
use sim_app::insight::WorkspaceColour;

/// What of the scene the controls here speak of.
pub struct Looked<'a> {
    pub scene: &'a Scene,
    pub bounds: Option<(Vec3, Vec3)>,
    pub shown: &'a Shown,
    pub measure: Option<&'a Measure>,
    pub reading: Option<Reading>,
}

const AXES: [&str; 3] = ["x", "y", "z"];

/// A part's name, numbered where the scene has more of them.
pub fn part_name(model: &Model, parts: &[(Key, bool)], (id, nth): Key) -> String {
    let name = model.tr.tr(&format!("part-{id}")).to_string();
    let more = parts.iter().filter(|((other, _), _)| *other == id).count() > 1;
    if more { format!("{name} {}", nth + 1) } else { name }
}

/// The rows of tools, all of them with `open`, else only those in use.
pub fn rows(ui: &mut Ui, model: &Model, overlays: Overlays, looked: &Looked, open: bool, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let mut shown = overlays;
    if open || overlays.section.is_some() {
        section(ui, model, &mut shown, looked.bounds, looked.scene.tool);
    }
    if open || looked.measure.is_some() {
        measure(ui, model, looked, actions);
    }
    if open || overlays.follow || overlays.reach {
        ui.horizontal_wrapped(|ui| {
            ui.checkbox(&mut shown.follow, tr("ui-view-follow")).on_hover_text(tr("ui-view-follow-hint"));
            ui.checkbox(&mut shown.reach, tr("ui-view-reach")).on_hover_text(tr("ui-view-reach-hint"));
        });
    }
    if overlays.reach {
        reach(ui, model, actions);
    }
    if open || overlays.engagement || overlays.axial {
        ui.horizontal_wrapped(|ui| {
            ui.checkbox(&mut shown.engagement, tr("ui-engagement")).on_hover_text(tr("ui-engagement-hint"));
            ui.checkbox(&mut shown.axial, tr("ui-axial")).on_hover_text(tr("ui-axial-hint"));
            if shown.axial {
                for (i, path) in looked.scene.paths.iter().enumerate() {
                    if let Some(force) = path.force_n {
                        ui.colored_label(
                            ink(if force >= 0. { measured() } else { planned() }),
                            format!("{} {}   {force:+.3} {}", tr("ui-force-path"), i + 1, tr("unit-newton")),
                        );
                    }
                }
                let peak = crate::mechanism::axial_peak(&looked.scene.parts);
                if peak > 0.0 {
                    ui.colored_label(ink(measured()), tr("ui-axial-pull"));
                    ui.colored_label(ink(planned()), tr("ui-axial-push"));
                    ui.monospace(model.tr.tr_arg("ui-axial-range", &format!("{:.3}", peak / 1e6)));
                } else {
                    ui.weak(tr("ui-axial-none"));
                }
            }
        });
    }
    parts(ui, model, looked, open, actions, &mut shown);
    if let Some(mut ex) = shown.explode {
        ui.horizontal_wrapped(|ui| {
            ui.colored_label(ink(planned()), tr("ui-exploded")).on_hover_text(tr("ui-exploded-hint"));
            ui.label(format!("{} {}", tr(&format!("part-{}", ex.key.0)), ex.key.1 + 1));
            if looked.measure.is_some() || model.views.machine_hidden() {
                ui.weak(tr("ui-exploded-wait"));
            } else {
                for (i, key) in AXES.iter().enumerate() {
                    ui.radio_value(&mut ex.axis, i, *key);
                }
                let range = looked.bounds.map_or(1.0, |(a, b)| f64::from(a.distance(b))).max(0.1) * 1e3;
                let mut mm = ex.metres * 1e3;
                if ui.add(slide(&mut mm, -range..=range).fixed_decimals(1).suffix(" mm")).changed() {
                    ex.metres = mm * 1e-3;
                }
            }
            shown.explode = (!ui.button(tr("ui-exploded-reset")).clicked()).then_some(ex);
        });
    }
    if shown != overlays {
        actions.push(Action::Overlays(shown));
    }
}

fn section(ui: &mut Ui, model: &Model, shown: &mut Overlays, bounds: Option<(Vec3, Vec3)>, tool: Option<[f64; 3]>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    ui.horizontal_wrapped(|ui| {
        let mut on = shown.section.is_some();
        if ui.checkbox(&mut on, tr("ui-view-section")).on_hover_text(tr("ui-view-section-hint")).changed() {
            shown.section_offset = None;
            shown.section = on.then(|| Section::through(bounds, 1));
        }
        let Some(section) = &mut shown.section else { return };
        for (axis, name) in AXES.into_iter().enumerate() {
            if ui.radio(section.axis == axis, name).clicked() && section.axis != axis {
                *section = Section::through(bounds, axis);
            }
        }
        let (low, high) = Section::range(bounds, section.axis);
        let mut follow = shown.section_offset.is_some();
        if ui.add_enabled(tool.is_some() || follow, Checkbox::new(&mut follow, tr("ui-section-tool"))).changed() {
            shown.section_offset = follow.then_some(0.0);
        }
        let (key, value, range) = if let Some(offset) = &mut shown.section_offset {
            ("ui-section-offset", offset, (low - high)..=(high - low))
        } else {
            ("ui-view-section-at", &mut section.at, low..=high)
        };
        let mut at = *value * 1e3;
        let slider = slide(&mut at, *range.start() * 1e3..=*range.end() * 1e3)
            .fixed_decimals(2)
            .suffix(format!(" {}", tr("unit-mm")));
        if named(ui.add(slider), &tr(key)).changed() {
            *value = at / 1e3;
        }
        if follow {
            ui.monospace(format!("{} {:+.2} mm", AXES[section.axis], section.at * 1e3));
        }
        if ui.button(tr("ui-view-section-flip")).on_hover_text(tr("ui-view-section-flip-hint")).clicked() {
            section.before = !section.before;
        }
    });
}

fn measure(ui: &mut Ui, model: &Model, looked: &Looked, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    ui.horizontal_wrapped(|ui| {
        let mut on = looked.measure.is_some();
        if ui.checkbox(&mut on, tr("ui-measure")).on_hover_text(tr("ui-measure-hint")).changed() {
            actions.push(Action::Measure(on.then(Measure::default)));
        }
        let Some(measure) = looked.measure else { return };
        for (between, key) in [(Between::Points, "ui-measure-points"), (Between::Parts, "ui-measure-parts")] {
            let hint = tr(&format!("{key}-hint"));
            if ui.radio(measure.between == between, tr(key)).on_hover_text(hint).clicked() && measure.between != between
            {
                actions.push(Action::Measure(Some(Measure { between, picks: Vec::new() })));
            }
        }
        if !measure.picks.is_empty() && ui.button(tr("ui-measure-anew")).clicked() {
            actions.push(Action::Measure(Some(Measure { picks: Vec::new(), ..measure.clone() })));
        }
    });
    let Some(measure) = looked.measure else { return };
    let parts = crate::shown::list(&looked.scene.parts, looked.shown);
    let name = |on: Anchor| match on {
        Anchor::Part(id, nth) => {
            let keys = crate::shown::keys(&looked.scene.parts);
            let index = looked.scene.parts.iter().enumerate().filter(|(_, p)| p.id == id).nth(nth).map(|(i, _)| i);
            index.map(|i| part_name(model, &parts, keys[i])).unwrap_or_default()
        }
        Anchor::Link(i) => looked.scene.frames.get(i).map(|f| f.id.clone()).unwrap_or_default(),
        Anchor::Obstacle(i) => model.tr.tr_arg("ui-measure-obstacle", &(i + 1).to_string()),
        Anchor::Stand => tr("ui-measure-stand"),
        Anchor::Floor => tr("ui-measure-floor"),
        Anchor::Place => tr("ui-measure-place"),
    };
    let names: Vec<String> = measure.picks.iter().map(|p| name(p.on)).collect();
    if names.len() < 2 {
        let next = match (measure.between, names.is_empty()) {
            (Between::Points, true) => "ui-measure-first-point",
            (Between::Points, false) => "ui-measure-second-point",
            (Between::Parts, true) => "ui-measure-first-part",
            (Between::Parts, false) => "ui-measure-second-part",
        };
        let so_far: String = names.iter().map(|n| format!("{n} – ")).collect();
        ui.label(format!("{so_far}{}", tr(next)));
        return;
    }
    ui.label(names.join(" – "));
    match &looked.reading {
        Some(reading) => {
            for line in said(model, measure.between, reading) {
                ui.label(RichText::new(line).color(ink(measured())));
            }
            if model.exaggeration != 1.0 {
                let factor = numbers::shown(&format!("{:.0}", model.exaggeration));
                ui.weak(model.tr.tr_arg("ui-measure-exaggerated", &factor));
            }
        }
        None => drop(ui.weak(tr("ui-measure-gone"))),
    }
}

/// A reading in words, what it measures first.
pub fn said(model: &Model, between: Between, reading: &Reading) -> Vec<String> {
    let mm = |v: f32| format!("{:.2}", v * 1e3);
    let unit = model.tr.tr("unit-mm");
    if reading.overlap {
        return vec![model.tr.tr("ui-measure-overlap").to_string()];
    }
    let key = if between == Between::Points { "ui-measure-distance" } else { "ui-measure-nearest" };
    let mut lines = vec![format!("{} {} {unit}", model.tr.tr(key), mm(reading.distance))];
    let along = AXES.iter().zip(reading.along()).map(|(axis, v)| format!("Δ{axis} {} {unit}", mm(v)));
    lines.push(along.collect::<Vec<_>>().join(", "));
    if let Some((xy, bearing, inclination)) = reading.direction() {
        let heading = bearing.map_or("–".to_string(), |angle| format!("{angle:+.2}°"));
        lines.push(format!(
            "{} {} {unit} · {} {heading} · {} {inclination:+.2}°",
            model.tr.tr("ui-measure-plane"),
            mm(xy),
            model.tr.tr("ui-measure-heading"),
            model.tr.tr("ui-measure-slope")
        ));
    }
    if let Some((angle, of)) = reading.angle {
        let (key, apart) = match of {
            Angle::Faces => ("ui-measure-angle-faces", "ui-measure-apart-faces"),
            Angle::Axes => ("ui-measure-angle-axes", "ui-measure-apart-axes"),
            Angle::FaceAxis => ("ui-measure-angle-face-axis", "ui-measure-apart-face-axis"),
        };
        match reading.apart {
            Some(by) => lines.push(format!("{} {} {unit}", model.tr.tr(apart), mm(by))),
            None => lines.push(format!("{} {:.2}°", model.tr.tr(key), angle.to_degrees())),
        }
    }
    lines.iter().map(|line| numbers::shown(line)).collect()
}

/// The body of the places the tool reaches: what it is coloured by, and how it was come by.
fn reach(ui: &mut Ui, model: &Model, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let Some(found) = model.reach() else {
        ui.horizontal(|ui| {
            ui.spinner();
            ui.weak(tr("ui-view-reach-working"));
        });
        return;
    };
    let Some(reach) = found else {
        ui.weak(tr("ui-view-reach-none"));
        return;
    };
    let by = model.inputs.workspace_by;
    if !reach.condition.is_empty() {
        ui.horizontal_wrapped(|ui| {
            let mut picked = by;
            ui.radio_value(&mut picked, WorkspaceColour::Condition, tr("quantity-condition-number"));
            ui.radio_value(&mut picked, WorkspaceColour::Acceleration, tr("ui-workspace-acceleration"))
                .on_hover_text(tr("ui-workspace-acceleration-hint"));
            if picked != by {
                actions.push(Action::Inputs(Inputs { workspace_by: picked, ..model.inputs.clone() }));
            }
        });
        let top = reach.acceleration.iter().copied().fold(0.0, f64::max);
        workspace_scale(ui, model, by, (reach.limit, top));
    }
    let mut notes = Vec::new();
    if reach.within > 0.0 {
        let mm = numbers::shown(&format!("{:.0}", (reach.within * 1e3).max(1.0)));
        notes.push(model.tr.tr_arg("ui-view-reach-within", &mm));
    }
    if reach.middle {
        notes.push(tr("ui-view-reach-middle"));
    }
    if !notes.is_empty() {
        ui.weak(notes.join(" "));
    }
}

/// Which parts are drawn. That some are not is said also with the controls folded.
fn parts(ui: &mut Ui, model: &Model, looked: &Looked, open: bool, actions: &mut Vec<Action>, overlays: &mut Overlays) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let hides = !looked.shown.all();
    if !open && !hides {
        return;
    }
    let parts = crate::shown::list(&looked.scene.parts, looked.shown);
    let hidden = parts.iter().filter(|p| !p.1).count();
    if hides {
        ui.horizontal_wrapped(|ui| {
            let said = model.tr.tr_arg("ui-parts-hidden", &hidden.to_string());
            ui.colored_label(ink(planned()), format!("{} {said}", sign(planned()))).on_hover_text(tr("ui-parts-hint"));
            if ui.button(tr("ui-parts-all")).clicked() {
                actions.push(Action::Shown(Shown::default()));
            }
        });
    }
    if !open {
        return;
    }
    egui::CollapsingHeader::new(tr("ui-parts")).id_salt("view-parts").show(ui, |ui| {
        ui.weak(tr("ui-parts-hint"));
        ScrollArea::vertical().max_height(180.0).show(ui, |ui| {
            for (key, on) in &parts {
                ui.horizontal(|ui| {
                    let (mut on, name) = (*on, part_name(model, &parts, *key));
                    if ui.checkbox(&mut on, &name).changed() {
                        let mut shown = looked.shown.clone();
                        shown.show(*key, on);
                        actions.push(Action::Shown(shown));
                    }
                    if ui.small_button(tr("ui-explode")).on_hover_text(tr("ui-exploded-hint")).clicked() {
                        let distance = looked.bounds.map_or(0.1, |(a, b)| f64::from(a.distance(b)) * 0.15);
                        overlays.explode = Some(crate::mechanism::Explode { key: *key, axis: 2, metres: distance });
                    }
                    let alone = ui.small_button(tr("ui-parts-alone"));
                    if named(alone, &format!("{}: {name}", tr("ui-parts-alone"))).clicked() {
                        actions.push(Action::Shown(Shown::alone(*key)));
                    }
                });
            }
        });
    });
}

/// What the colours of the parts stand for, where the scene drawn has such: their warmth, a belt's pull, the load.
pub fn legends(ui: &mut Ui, model: &Model, overlays: Overlays, scene: &Scene) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    // In one row, since most machines have both always: what stands here covers the view.
    ui.horizontal_wrapped(|ui| {
        if overlays.field != Field::Off {
            let (factor, unit) = if overlays.field == Field::Stress { (1e-6, "MPa") } else { (1.0, "K") };
            let id = overlays.field.id();
            ui.label(tr(&format!("ui-legend-{id}"))).on_hover_text(tr(&format!("ui-view-field-{id}-hint")));
            let paths = scene
                .paths
                .iter()
                .filter(|_| overlays.field == Field::Temperature)
                .filter_map(|p| p.peak())
                .map(|x| x as f32);
            if paths.clone().next().is_some() {
                ui.label(tr("ui-thermal-path"));
            }
            if paths.clone().next().is_some() || scene.parts.iter().any(|p| overlays.field.known(p)) {
                let top = format!("{:.0} {}", overlays.field_top * factor, unit);
                scale_bar(ui, "0", &top, crate::field::field_color);
                let mut values =
                    scene.parts.iter().filter_map(|p| overlays.field.peak(p)).chain(paths).filter(|x| x.is_finite());
                if let Some(peak) = values.next().map(|x| values.fold(x, f32::max)) {
                    ui.monospace(format!("{} {:.3} {unit}", tr("ui-field-maximum"), peak * factor));
                }
                ui.weak(tr("ui-legend-unknown"));
            } else {
                ui.colored_label(
                    ink(planned()),
                    format!("{} {}", sign(planned()), tr(&format!("ui-legend-{id}-none"))),
                );
            }
            return;
        }
        if scene.parts.iter().any(|p| p.heat.is_some()) {
            ui.label(tr("ui-legend-heat")).on_hover_text(tr("ui-legend-heat-hint"));
            scale_bar(ui, "0 %", "100 %", sim_core::scene::heat_color);
            let [r, g, b] = sim_core::scene::heat_color(1.1).map(|c| (c * 255.0) as u8);
            ui.colored_label(Color32::from_rgb(r, g, b), "■ > 100 %");
        }
        if scene.parts.iter().any(|p| p.highlight != 0.0) {
            // A scale does not go to the next row by itself as a word does.
            if ui.available_size_before_wrap().x < 360.0 {
                ui.end_row();
            }
            ui.label(tr("ui-legend-belt")).on_hover_text(tr("ui-legend-belt-hint"));
            let color = |f: f32| sim_core::scene::part_color(sim_core::scene::BELT_COLOR, 2.0 * f - 1.0, None);
            scale_bar(ui, "0 %", "200 %", color);
        }
    });
    if overlays.load {
        ui.horizontal_wrapped(|ui| match model.cycle_report {
            Some(_) => {
                for (color, key, share) in [
                    (passing(), "ui-load-room", "≤ 90 %"),
                    (planned(), "ui-load-close", "90–100 %"),
                    (over_limit(), "ui-load-over", "> 100 %"),
                ] {
                    ui.label(RichText::new(format!("{} {} ({share})", sign(color), tr(key))).color(ink(color)));
                }
            }
            None => drop(ui.label(RichText::new(tr("ui-verdicts-none")).small().color(dim()))),
        });
    }
}

/// The CAD file the picked part is drawn from in place of its simple shape: chosen, turned, taken away.
pub fn cad_file(
    ui: &mut Ui,
    model: &Model,
    scene: &Scene,
    library: Option<&crate::maker_cad::Library>,
    part: Key,
    actions: &mut Vec<Action>,
) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    if model.views.machine_hidden() {
        return;
    }
    let (id, nth) = part;
    let entry = crate::cad_files::entry_of(model, id, nth);
    let many = scene.parts.iter().filter(|p| p.id == id).count() > 1;
    let mut ask = |pick| actions.push(Action::CadPart(pick));
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("ui-mesh")).on_hover_text(tr("ui-mesh-hint"));
        let name = entry.as_ref().map_or_else(|| tr("ui-mesh-none"), |e| e.file.clone());
        ui.label(RichText::new(name).small().color(dim()));
    });
    ui.horizontal_wrapped(|ui| {
        if ui.small_button(tr("ui-mesh-choose")).on_hover_text(tr("ui-mesh-choose-hint")).clicked() {
            ask(CadPick::Choose { part, all: false });
        }
        if many && ui.small_button(tr("ui-mesh-choose-all")).on_hover_text(tr("ui-mesh-choose-hint")).clicked() {
            ask(CadPick::Choose { part, all: true });
        }
        if entry.is_none() {
            return;
        }
        for (axis, name) in AXES.into_iter().enumerate() {
            let turn = ui.small_button(model.tr.tr_arg("ui-mesh-turn", name)).on_hover_text(tr("ui-mesh-turn-hint"));
            if turn.clicked() {
                ask(CadPick::Turn { part, axis });
            }
        }
        if ui.small_button(tr("ui-mesh-remove")).clicked() {
            ask(CadPick::Remove(part));
        }
    });
    // The maker's own model of the part the config names.
    let named = crate::maker_cad::named(&model.config, &model.session.motors);
    let count = scene.parts.iter().filter(|p| p.id == id).count();
    let Some(named) = crate::maker_cad::of(&named, id, nth, count) else { return };
    ui.horizontal_wrapped(|ui| {
        ui.label(&named.number);
        if let Some(page) = crate::maker_cad::page(&named.maker, &named.number) {
            let hint = format!("{}\n{page}", tr("ui-cad-page-hint"));
            if ui.small_button(tr("ui-cad-page")).on_hover_text(hint).clicked() {
                ask(CadPick::Page(page));
            }
        }
        if ui.small_button(tr("ui-cad-folder")).on_hover_text(tr("ui-cad-folder-hint")).clicked() {
            ask(CadPick::Folder);
        }
        if let Some(library) = library {
            let found = library.find(&named.number).filter(|_| entry.is_none());
            let shown = found.unwrap_or(&library.dir).to_string_lossy().into_owned();
            let key = if found.is_some() { "ui-cad-found" } else { "ui-cad-not-found" };
            ui.label(RichText::new(tr(key)).small().color(dim())).on_hover_text(shown);
            if ui.small_button(tr("ui-cad-folder-off")).clicked() {
                ask(CadPick::NoFolder);
            }
        }
    });
}
