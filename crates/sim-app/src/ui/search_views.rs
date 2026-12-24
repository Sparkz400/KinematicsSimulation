//! The search tab (every option of `sim-cli search`, the ranked table, the heat map of the checks, cost against margin
//! with the front, the top candidates' operating points, why each failed, the ratio sweep and the kinematics
//! comparison) and the path tab's maps of peak torque and following error. What they show comes from
//! `sim_app::search_views`; the grid painter is the workspace map's as well.

use super::*;
use egui_plot::MarkerShape;
use sim_app::design::TakeOver;
use sim_app::search_views::{ViewJob, failure_line, failures, heatmap, scatter, vendors};
use sim_components::catalog::Drives;

/// A square map of `n` × `n` cells over the plane from `x` to `y` (low, high each): node (i, j) at the middle of its
/// cell, y upwards as in the plots.
pub(super) struct GridMap {
    pub rect: Rect,
    pub response: egui::Response,
    x: (f64, f64),
    y: (f64, f64),
    n: usize,
}

impl GridMap {
    /// Draws the map `side` pixels wide on the inset ground, cell k (row after row, j outer) in the colour `color`
    /// gives it, and nothing where it gives none.
    pub fn draw(
        ui: &mut Ui,
        side: f32,
        (x, y): ((f64, f64), (f64, f64)),
        n: usize,
        color: impl Fn(usize) -> Option<Color32>,
    ) -> Self {
        let (rect, response) = ui.allocate_exact_size(vec2(side, side), Sense::hover());
        let map = Self { rect, response, x, y, n };
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 0.0, inset());
        let cell = side / n as f32;
        for k in 0..n * n {
            if let Some(color) = color(k) {
                let centre = map.place(map.at(x, k % n), map.at(y, k / n));
                fill(&painter, Rect::from_center_size(centre, vec2(cell + 0.5, cell + 0.5)), color);
            }
        }
        map
    }

    /// The value of node i along a side from low to high.
    pub fn at(&self, (low, high): (f64, f64), i: usize) -> f64 {
        low + (high - low) * i as f64 / (self.n - 1) as f64
    }

    /// Where a point of the plane is on the screen.
    pub fn place(&self, x: f64, y: f64) -> egui::Pos2 {
        let (side, cell) = (self.rect.width(), self.rect.width() / self.n as f32);
        let (fx, fy) = ((x - self.x.0) / (self.x.1 - self.x.0), (y - self.y.0) / (self.y.1 - self.y.0));
        egui::pos2(
            self.rect.left() + cell / 2.0 + (side - cell) * fx as f32,
            self.rect.bottom() - cell / 2.0 - (side - cell) * fy as f32,
        )
    }

    /// The node (i, j) under the pointer, where it is over the map.
    pub fn hovered(&self) -> Option<(usize, usize)> {
        let pointer = self.response.hover_pos()?;
        let side = self.rect.width();
        let (fx, fy) =
            (((pointer.x - self.rect.left()) / side) as f64, ((self.rect.bottom() - pointer.y) / side) as f64);
        let n = self.n;
        Some((((fx * n as f64) as usize).min(n - 1), ((fy * n as f64) as usize).min(n - 1)))
    }

    /// The span of each side, written in its corners.
    pub fn label_axes(&self, ui: &Ui, across: String, up: String) {
        let painter = ui.painter_at(self.rect);
        let label = |pos: egui::Pos2, align: egui::Align2, text: String| {
            painter.text(pos, align, text, FontId::proportional(sized(11.0)), dim())
        };
        label(
            self.rect.left_bottom() + vec2(2.0, -2.0),
            egui::Align2::LEFT_BOTTOM,
            format!("{across} {} … {}", short(self.x.0), short(self.x.1)),
        );
        label(
            self.rect.left_top() + vec2(2.0, 2.0),
            egui::Align2::LEFT_TOP,
            format!("{up} {} … {}", short(self.y.0), short(self.y.1)),
        );
    }
}

/// A colour of the trail's scale for `f` between 0 and 1.
pub(super) fn scale_color(f: f64) -> Color32 {
    let [r, g, b] = trail_color(f.clamp(0.0, 1.0) as f32).map(|c| (c.clamp(0.0, 1.0) * 255.0) as u8);
    Color32::from_rgb(r, g, b)
}

/// The colour of a check's utilisation: the scale up to 1, red above it.
fn utilisation_color(u: f64) -> Option<Color32> {
    u.is_finite()
        .then(|| if u > 1.0 { over_limit() } else { scale_color(u) })
        .or((u == f64::INFINITY).then_some(over_limit()))
}

/// The motor search: its options as `sim-cli search` takes them, the ranked table with a button per row that names
/// the candidate in the running config, and the views of what it found; the ratio sweep and the kinematics comparison.
pub(super) fn search(ui: &mut Ui, model: &Model, inputs: &mut Inputs, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let found = model.search_table();
    ui.horizontal_wrapped(|ui| {
        // Each list after its name, as the fields: a name after its list read as the name of the field after it.
        room_for_list(ui, 60.0);
        ui.label(tr("ui-search-supply"));
        ComboBox::from_id_salt("search-supply").selected_text(&inputs.supply).width(60.0).show_ui(ui, |ui| {
            for &supply in sim_components::catalog::supplies() {
                ui.selectable_value(&mut inputs.supply, supply.to_string(), supply);
            }
        });
        let vendor = |v: &str| {
            if v.is_empty() {
                tr("ui-search-vendor-none")
            } else if v == "all" {
                tr("ui-search-vendor-all")
            } else {
                v.to_string()
            }
        };
        let s = &mut inputs.search;
        room_for_list(ui, 90.0);
        ui.label(tr("ui-search-vendor"));
        ComboBox::from_id_salt("search-vendor").selected_text(vendor(&s.vendor)).width(90.0).show_ui(ui, |ui| {
            for v in ["", "all"].into_iter().chain(vendors()) {
                ui.selectable_value(&mut s.vendor, v.to_string(), vendor(v));
            }
        });
        ui.label(tr("ui-search-series"));
        ui.add(TextEdit::singleline(&mut inputs.series).hint_text(tr("ui-search-series-hint")).desired_width(90.0));
        ui.label(tr("ui-search-gearboxes"));
        series_list(ui, model, "search-gearboxes", "ui-search-gearboxes-keep", &mut inputs.gearboxes);
        ui.checkbox(&mut inputs.axes, tr("ui-search-axes"));
    });
    ui.horizontal_wrapped(|ui| {
        let s = &mut inputs.search;
        let drives = [
            (Drives::Paired, "ui-search-drives-paired"),
            (Drives::Neighbours, "ui-search-drives-neighbours"),
            (Drives::All, "ui-search-drives-all"),
        ];
        let named = drives.iter().find(|d| d.0 == s.drives).map_or(String::new(), |d| tr(d.1));
        room_for_list(ui, 110.0);
        ui.label(tr("ui-search-drives"));
        ComboBox::from_id_salt("search-drives").selected_text(named).width(110.0).show_ui(ui, |ui| {
            for (drives, key) in drives {
                ui.selectable_value(&mut s.drives, drives, tr(key));
            }
        });
        room_for_list(ui, 90.0);
        ui.label(tr("ui-search-rank-by")).on_hover_text(tr("ui-search-rank-by-hint"));
        let rank_name = |by: &str| {
            let key = format!("ui-search-rank-{by}");
            tr(if model.tr.has(&key) { &key } else { "ui-search-rank-mix" })
        };
        // One criterion from the list; a weighted mix ("cost=1,energy=0.5") typed in the field beside it.
        ComboBox::from_id_salt("search-rank-by").selected_text(rank_name(&s.rank_by)).width(90.0).show_ui(ui, |ui| {
            for (name, _) in sim_components::search::CRITERIA {
                ui.selectable_value(&mut s.rank_by, name.to_string(), rank_name(name));
            }
        });
        ui.add(TextEdit::singleline(&mut s.rank_by).hint_text(tr("ui-search-rank-mix-hint")).desired_width(110.0))
            .on_hover_text(tr("ui-search-rank-by-hint"));
        let motor = if s.motor.is_empty() { tr("ui-search-motor-all") } else { s.motor.clone() };
        room_for_list(ui, 80.0);
        ui.label(tr("ui-search-motor-id"));
        ComboBox::from_id_salt("search-motor").selected_text(motor).width(80.0).show_ui(ui, |ui| {
            ui.selectable_value(&mut s.motor, String::new(), tr("ui-search-motor-all"));
            for m in &model.session.motors {
                ui.selectable_value(&mut s.motor, m.id.to_string(), format!("{} ({})", tr(m.key), m.id));
            }
        });
        ui.label(tr("ui-search-duties")).on_hover_text(tr("ui-search-duties-hint"));
        ui.add(TextEdit::singleline(&mut s.duties).hint_text(tr("ui-search-duties-placeholder")).desired_width(160.0));
        ui.label(tr("ui-search-top"));
        ui.add(drag(&mut s.top).range(0..=6));
        run_button(ui, model, "ui-search-run", Analysis::Search, actions);
        if found.is_some() && ui.button(tr("ui-clear")).clicked() {
            actions.push(Action::Clear(Analysis::Search));
        }
    });
    if let Some(rows) = &found {
        heading(ui, model, "ui-search-ranked", Analysis::Search);
        table(
            ui,
            model,
            "ui-search-ranked",
            rows,
            Some((&tr("ui-search-use"), &mut |row| actions.push(Action::UseCandidate(row)))),
        );
    }
    if let Some((candidates, _)) = &model.candidates {
        check_map(ui, model, candidates);
        cost_margin(ui, model, candidates);
        operating_points(ui, model, candidates);
        failed(ui, model, candidates);
    }
    ui.separator();
    elements(ui, model, inputs, actions);
    ratio_sweep(ui, model, inputs, actions);
    ui.separator();
    kinematics(ui, model, inputs, actions);
}

/// A gearbox series typed (a size prefix such as "NRK070" too), with `none` as its hint where empty, and a menu
/// beside it of the catalogue's makers and series (`catalog::gearbox_series`) that fills it in.
fn series_list(ui: &mut Ui, model: &Model, id: &str, none: &str, series: &mut String) {
    let field = ui.add(TextEdit::singleline(series).id_salt(id).hint_text(model.tr.tr(none)).desired_width(110.0));
    named(field, model.tr.tr("ui-search-gearboxes"));
    let list = ui.menu_button("\u{25be}", |ui| {
        for g in std::iter::once(String::new()).chain(sim_components::catalog::gearbox_series()) {
            let label = if g.is_empty() { model.tr.tr(none).to_string() } else { g.clone() };
            if ui.selectable_label(*series == g, label).clicked() {
                *series = g;
                ui.close();
            }
        }
    });
    named(list.response, model.tr.tr("ui-pick-from-list"));
}

/// Rows of the heat map: the first of the ranking.
const MAP_ROWS: usize = 40;

/// A map's cell in its colour, crossed out where that says over the limit.
fn fill(painter: &egui::Painter, cell: Rect, color: Color32) {
    painter.rect_filled(cell, 0.0, color);
    if color == over_limit() {
        let line = Stroke::new(1.0, Color32::from_rgb(20, 24, 28));
        let inner = cell.shrink(0.2 * cell.height());
        painter.line_segment([inner.left_top(), inner.right_bottom()], line);
        painter.line_segment([inner.left_bottom(), inner.right_top()], line);
    }
}

/// The candidates × checks heat map: per candidate in the order of the ranking, per check its utilisation in the
/// trail's colours up to 1 and red above; the checks' names written upwards over their columns.
fn check_map(ui: &mut Ui, model: &Model, candidates: &[sim_components::catalog::Candidate]) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let map = heatmap(candidates);
    if map.checks.is_empty() {
        return;
    }
    heading(ui, model, "ui-search-heatmap", Analysis::Search);
    let rows = map.rows.len().min(MAP_ROWS);
    let (label_w, head_h, row_h) = (130.0, 150.0, 14.0);
    let col_w = ((ui.available_width() - label_w) / map.checks.len() as f32).clamp(8.0, 22.0);
    let size = vec2(label_w + col_w * map.checks.len() as f32, head_h + row_h * rows as f32);
    let (rect, response) = ui.allocate_exact_size(size, Sense::hover());
    let painter = ui.painter_at(rect);
    let font = FontId::proportional(sized(10.0));
    for (j, check) in map.checks.iter().enumerate() {
        let galley = painter.layout_no_wrap(tr(&model.check_key(check, None)), font.clone(), dim());
        let pos = egui::pos2(rect.left() + label_w + col_w * (j as f32 + 0.5) - 6.0, rect.top() + head_h - 2.0);
        painter.add(egui::epaint::TextShape::new(pos, galley, dim()).with_angle(-std::f32::consts::FRAC_PI_2));
    }
    for (i, (row, c)) in map.rows.iter().zip(candidates).take(rows).enumerate() {
        let top = rect.top() + head_h + row_h * i as f32;
        let name = if c.article.is_empty() { c.axis.clone() } else { format!("{} {}", i + 1, c.article) };
        painter.text(
            egui::pos2(rect.left(), top + row_h / 2.0),
            egui::Align2::LEFT_CENTER,
            name,
            font.clone(),
            chalk(),
        );
        for (j, &u) in row.iter().enumerate() {
            if let Some(color) = utilisation_color(u) {
                let left = rect.left() + label_w + col_w * j as f32;
                fill(&painter, Rect::from_min_size(egui::pos2(left, top), vec2(col_w - 1.0, row_h - 1.0)), color);
            }
        }
    }
    if let Some(pointer) = response.hover_pos() {
        let (i, j) = (
            ((pointer.y - rect.top() - head_h) / row_h).floor(),
            ((pointer.x - rect.left() - label_w) / col_w).floor(),
        );
        if i >= 0.0 && j >= 0.0 && (i as usize) < rows && (j as usize) < map.checks.len() {
            let (i, j) = (i as usize, j as usize);
            let u = map.rows[i][j];
            response.on_hover_text(format!(
                "{} · {}: {}",
                candidates[i].article,
                tr(&model.check_key(map.checks[j], None)),
                if u.is_nan() { String::new() } else { short(u) }
            ));
        }
    }
    ui.horizontal(|ui| {
        scale_bar(ui, "0", "1", trail_color);
        ui.colored_label(ink(over_limit()), format!("{} {}", sign(over_limit()), tr("ui-search-heatmap-over")));
    });
}

/// Cost (installed mass) against the worst margin, coloured by the energy per cycle; the front (`search::front`) drawn
/// larger and joined by a line, the failing ones hollow.
fn cost_margin(ui: &mut Ui, model: &Model, candidates: &[sim_components::catalog::Candidate]) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let points = scatter(candidates);
    if points.is_empty() {
        return;
    }
    heading(ui, model, "ui-search-scatter", Analysis::Search);
    ui.weak(tr("ui-search-scatter-hint"));
    let energies = points.iter().map(|p| p.energy).filter(|e| e.is_finite());
    let (low, high) = energies.clone().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), e| (l.min(e), h.max(e)));
    let mut front: Vec<[f64; 2]> = points.iter().filter(|p| p.front).map(|p| [p.cost, p.margin]).collect();
    front.sort_by(|a, b| a[0].total_cmp(&b[0]));
    plot("search-scatter").height(200.0).x_axis_label(tr("ui-search-cost")).y_axis_label(tr("ui-search-margin")).show(
        ui,
        |plot| {
            plot.hline(HLine::new(tr("ui-search-margin"), 0.0).color(over_limit()).style(LineStyle::dashed_dense()));
            plot.line(Line::new(tr("ui-search-front"), front.clone()).color(chalk()).width(1.2));
            for p in &points {
                let f = if high > low { (p.energy - low) / (high - low) } else { 0.5 };
                let color = if p.energy.is_finite() { scale_color(f) } else { dim() };
                let c = &candidates[p.index];
                plot.points(
                    Points::new(format!("{} {} · {}", p.index + 1, c.article, c.drive), vec![[p.cost, p.margin]])
                        .color(color)
                        .shape(if p.front { MarkerShape::Diamond } else { MarkerShape::Circle })
                        .filled(p.passes)
                        .radius(if p.front { 5.0 } else { 3.0 }),
                );
            }
        },
    );
    ui.horizontal(|ui| {
        ui.weak(tr("ui-search-energy"));
        scale_bar(ui, &short(low), &short(high), trail_color);
    });
}

/// The best candidates' operating points on their motor's torque-speed curves, a plot each. A simple version of the
/// cycle's (`torque_speed`): the curves of the candidate's motor and drive, its points per motor.
fn operating_points(ui: &mut Ui, model: &Model, candidates: &[sim_components::catalog::Candidate]) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let ran = candidates.iter().enumerate().filter(|(_, c)| c.result.is_some());
    let shown: Vec<_> =
        ran.zip(&model.views.curves).filter_map(|((i, c), curves)| Some((i, c, curves.as_ref()?))).collect();
    if shown.is_empty() {
        return;
    }
    heading(ui, model, "ui-search-curves", Analysis::Search);
    key_row(ui, &[(tr("ui-points-curve"), Color32::GRAY, true), (tr("ui-points-s1"), chalk(), true)]);
    for (i, c, curves) in shown {
        ui.label(format!("{} {} · {} · {}", i + 1, c.article, c.drive, c.supply));
        let Some((load, _)) = &c.result else { continue };
        // The units of the motor the candidate sizes (one article on every motor is of the first one's kind).
        let k = model.session.motors.iter().position(|m| m.id == c.motor).unwrap_or(0);
        let rpm = model.motor_speed_scale(k);
        let scaled = |line: &Vec<[f64; 2]>| line.iter().map(|[s, t]| [s * rpm, *t]).collect::<Vec<_>>();
        plot(("search-points", i))
            .height(140.0)
            .x_axis_label(model.motor_speed_label(k))
            .y_axis_label(model.motor_torque_label(k))
            .show(ui, |plot| {
                let motors = load.motors.iter().filter(|m| c.motor.is_empty() || m.id == c.motor);
                for (m, color) in motors.zip(colours().iter().cycle()) {
                    let points: Vec<[f64; 2]> = m.points.iter().map(|(s, t)| [s * rpm, *t]).collect();
                    plot.points(
                        Points::new(m.id.to_string(), points)
                            .color(*color)
                            .shape(shape(*color))
                            .radius(if told_apart() { 3.0 } else { 1.0 }),
                    );
                }
                for (k, line) in curves.iter().flat_map(|chart| chart.peak.iter().chain(chart.s1.iter()).enumerate()) {
                    let (key, color, style) = if k < 2 {
                        ("ui-points-curve", Color32::GRAY, LineStyle::dashed_dense())
                    } else {
                        ("ui-points-s1", chalk(), LineStyle::dotted_dense())
                    };
                    plot.line(Line::new(tr(key), scaled(line)).color(color).style(style).width(1.5));
                }
            });
    }
}

/// Failing candidates listed: the first ten that ran, each with its failing checks and their values.
fn failed(ui: &mut Ui, model: &Model, candidates: &[sim_components::catalog::Candidate]) {
    let keys: Vec<&str> = model.session.motors.iter().map(|m| m.key).collect();
    let failing: Vec<_> = candidates.iter().enumerate().filter(|(_, c)| !failures(c).is_empty()).take(10).collect();
    if failing.is_empty() {
        return;
    }
    heading(ui, model, "ui-search-failures", Analysis::Search);
    for (i, c) in failing {
        egui::CollapsingHeader::new(format!("{} {} · {}", i + 1, c.article, c.drive)).id_salt(("failed", i)).show(
            ui,
            |ui| {
                for v in failures(c) {
                    ui.colored_label(ink(over_limit()), failure_line(&model.tr, v, &keys, &model.session.motor_linear));
                }
            },
        );
    }
}

/// Every coupling, brake, pinion, valve, ... of the catalogue tried on the cycle, those that pass each to be taken over;
/// nothing on a machine that has no place for any.
fn elements(ui: &mut Ui, model: &Model, inputs: &mut Inputs, actions: &mut Vec<Action>) {
    use sim_components::catalog::{ELEMENTS, has_place};
    /// How many of the passing ones are listed, the lightest first.
    const LISTED: usize = 10;
    let tr = |key: &str| model.tr.tr(key).to_string();
    let kinds: Vec<&'static str> = ELEMENTS.iter().map(|e| e.key).filter(|k| has_place(&model.config, k)).collect();
    let Some(&first) = kinds.first() else { return };
    ui.horizontal_wrapped(|ui| {
        ui.strong(tr("ui-elements"));
        ui.weak(tr("ui-elements-hint"));
    });
    let kind = kinds.iter().copied().find(|k| *k == inputs.search.element).unwrap_or(first);
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("ui-elements-kind"));
        let named = |kind: &str| tr(&format!("ui-parts-{kind}"));
        ComboBox::from_id_salt("search-element").selected_text(named(kind)).width(150.0).show_ui(ui, |ui| {
            for k in &kinds {
                ui.selectable_value(&mut inputs.search.element, k.to_string(), named(k));
            }
        });
        view_button(ui, model, ViewJob::Elements(kind), actions);
    });
    if let Some((config, kind, found)) = &model.views.elements {
        outdated_mark(ui, model, config);
        let passing = found.iter().filter(|c| c.passes()).count();
        if passing == 0 {
            ui.colored_label(ink(noted()), tr("ui-elements-none"));
        } else {
            ui.label(model.tr.tr_arg("ui-elements-count", &format!("{passing} / {}", found.len())));
        }
        let listed = || found.iter().enumerate().filter(|(_, c)| c.passes()).take(LISTED);
        let heads =
            [&format!("ui-parts-{kind}"), "report-maker", "report-weight", "ui-search-tightest", "ui-search-share"];
        let cells = |c: &sim_components::catalog::ElementCandidate| {
            let (check, share) = c.tightest().unwrap_or(("", 0.0));
            let mass = c.mass_kg.map_or("–".into(), |m| format!("{m:.3}"));
            let check = tr(&model.check_key(check, None));
            vec![c.name.clone(), c.maker.to_string(), mass, check, sim_app::model::short(share)]
        };
        if passing > 0 {
            copy_button(ui, model, "ui-copy-table", || {
                std::iter::once(heads.map(tr).to_vec()).chain(listed().map(|(_, c)| cells(c))).collect()
            });
        }
        Grid::new("search-elements").num_columns(6).striped(true).show(ui, |ui| {
            // The button first: the panel may be narrower than the table.
            ui.label("");
            for key in heads {
                ui.label(RichText::new(tr(key)).color(dim()));
            }
            ui.end_row();
            for (i, c) in listed() {
                let take = ui.push_id(("element", i), |ui| ui.small_button(tr("ui-take-over"))).inner;
                if take.on_hover_text(tr("ui-take-over-hint")).clicked() {
                    actions.push(Action::TakeOver(TakeOver::Element(i)));
                }
                let cells = cells(c);
                cells[..2].iter().for_each(|name| drop(ui.label(name)));
                cells[2..].iter().for_each(|cell| drop(ui.label(numbers::shown(cell))));
                ui.end_row();
            }
        });
        let estimated: std::collections::BTreeSet<_> = listed().flat_map(|(_, c)| &c.estimated).collect();
        if !estimated.is_empty() {
            let names: Vec<String> = estimated.iter().map(|e| tr(&format!("estimate-{e}"))).collect();
            ui.add(Label::new(format!("{}: {}", tr("ui-search-estimated"), names.join(", "))).wrap());
        }
    }
    ui.separator();
}

/// The ratio sweep: the inertia ratio and the tightest check over the swept gear ratio or pulley radius, with the
/// classic optimum, the best value for the cycle and the catalogue gearboxes around it marked.
fn ratio_sweep(ui: &mut Ui, model: &Model, inputs: &mut Inputs, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    ui.horizontal_wrapped(|ui| {
        ui.strong(tr("ui-ratio"));
        ui.weak(tr("ui-ratio-hint"));
    });
    let s = &mut inputs.search;
    ui.horizontal_wrapped(|ui| {
        for (key, label) in [("gearbox.ratio", "ui-ratio-gear"), ("geometry.pulley_radius_m", "ui-ratio-pulley")] {
            ui.radio_value(&mut s.sweep_key, key.to_string(), tr(label));
        }
        ui.label(tr("ui-ratio-from"));
        ui.add(drag(&mut s.sweep_from).speed(0.01).range(0.0..=1000.0));
        ui.label(tr("ui-ratio-to"));
        ui.add(drag(&mut s.sweep_to).speed(0.01).range(0.0..=1000.0));
        ui.label(tr("ui-ratio-count"));
        ui.add(drag(&mut s.sweep_count).range(2..=40));
        ui.label(tr("ui-search-gearboxes")).on_hover_text(tr("ui-ratio-snap-hint"));
        series_list(ui, model, "ratio-snap", "ui-ratio-snap-none", &mut s.sweep_snap);
        view_button(ui, model, ViewJob::Sweep, actions);
    });
    let Some((config, sweep)) = &model.views.sweep else { return };
    outdated_mark(ui, model, config);
    ui.label(format!(
        "{}: {}   {}: {}",
        tr("ui-ratio-classic"),
        short(sweep.classic),
        tr("ui-ratio-best"),
        short(sweep.best)
    ));
    let line = |f: &dyn Fn(&sim_components::search::SweepRow) -> f64| -> Vec<[f64; 2]> {
        sweep.rows.iter().map(|r| [r.value, f(r)]).filter(|p| p[1].is_finite()).collect()
    };
    let marks = |plot: &mut egui_plot::PlotUi| {
        plot.vline(VLine::new(tr("ui-ratio-classic"), sweep.classic).color(chalk()).style(LineStyle::dashed_dense()));
        plot.vline(VLine::new(tr("ui-ratio-best"), sweep.best).color(passing()));
    };
    let tightest = |r: &sim_components::search::SweepRow| r.tightest.map_or(f64::NAN, |t| t.1);
    let across = tr(if inputs.search.sweep_key == "gearbox.ratio" { "ui-ratio-gear" } else { "ui-ratio-pulley" });
    plot("ratio-inertia").height(140.0).x_axis_label(across.clone()).y_axis_label(tr("ui-kinematics-inertia")).show(
        ui,
        |plot| {
            plot.line(
                Line::new(tr("ui-kinematics-inertia"), line(&|r| r.inertia_ratio)).color(colours()[0]).width(1.8),
            );
            marks(plot);
        },
    );
    plot("ratio-margin").height(140.0).x_axis_label(across).y_axis_label(tr("ui-search-share")).show(ui, |plot| {
        plot.line(Line::new(tr("ui-search-share"), line(&tightest)).color(colours()[1]).width(1.8));
        plot.hline(HLine::new(tr("ui-search-share"), 1.0).color(over_limit()).style(LineStyle::dashed_dense()));
        for r in &sweep.snapped {
            plot.points(
                Points::new(r.gearbox.clone(), vec![[r.value, tightest(r)]])
                    .color(colours()[2])
                    .shape(MarkerShape::Square)
                    .radius(4.0),
            );
        }
        marks(plot);
    });
    if !sweep.snapped.is_empty() {
        key_row(ui, &[(tr("ui-ratio-catalogue"), colours()[2], true)]);
    }
}

/// The kinematics comparison: one task on several machines, the best candidate of each side by side.
fn kinematics(ui: &mut Ui, model: &Model, inputs: &mut Inputs, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    ui.horizontal_wrapped(|ui| {
        ui.strong(tr("ui-kinematics"));
        ui.weak(tr("ui-kinematics-hint"));
    });
    let s = &mut inputs.search;
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("ui-kinematics-task"));
        ui.add(TextEdit::singleline(&mut s.task_file).desired_width(200.0));
        ui.label(tr("ui-kinematics-machines")).on_hover_text(tr("ui-kinematics-machines-hint"));
        ui.add(TextEdit::singleline(&mut s.machines).desired_width(160.0));
        view_button(ui, model, ViewJob::Kinematics, actions);
    });
    let Some((config, rows, linear)) = &model.views.kinematics else { return };
    outdated_mark(ui, model, config);
    table(ui, model, "kinematics", &sim_app::search_views::kinematics_table(&model.tr, rows, linear), None);
}

/// The button that starts one of these views' computations, or a spinner while it runs.
pub(super) fn view_button(ui: &mut Ui, model: &Model, kind: ViewJob, actions: &mut Vec<Action>) {
    if model.views.running(kind) {
        ui.spinner();
    } else if ui.button(model.tr.tr("ui-view-run")).clicked() {
        actions.push(Action::RunView(kind));
    }
}

/// The mark on a result of a config that has changed since.
pub(super) fn outdated_mark(ui: &mut Ui, model: &Model, config: &sim_core::Config) {
    if *config != model.config {
        ui.colored_label(ink(noted()), model.tr.tr("ui-analysis-outdated"));
    }
}

/// The path tab's maps of peak torque and following error: from each node of a grid over a plane of two axes a short
/// move along one axis (`search_views::move_map`), run in the background.
pub(super) fn move_maps(ui: &mut Ui, model: &Model, inputs: &mut Inputs, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let axes = &model.session.axes;
    if axes.len() < 2 {
        return;
    }
    ui.separator();
    ui.horizontal_wrapped(|ui| {
        ui.strong(tr("ui-map"));
        ui.weak(tr("ui-map-hint"));
    });
    let name = |i: usize| format!("{} [{}]", tr(axes[i].key), axes[i].unit);
    let m = &mut inputs.map;
    ui.horizontal_wrapped(|ui| {
        let planes: Vec<[usize; 2]> =
            [[0, 1], [0, 2], [1, 2]].into_iter().filter(|p| p[1] < axes.len().min(3)).collect();
        let plane_name = |p: [usize; 2]| format!("{} – {}", tr(axes[p[0]].key), tr(axes[p[1]].key));
        room_for_list(ui, 100.0);
        ui.label(tr("ui-map-plane"));
        ComboBox::from_id_salt("map-plane").selected_text(plane_name(m.plane)).show_ui(ui, |ui| {
            for p in planes {
                ui.selectable_value(&mut m.plane, p, plane_name(p));
            }
        });
        room_for_list(ui, 100.0);
        ui.label(tr("ui-map-axis"));
        ComboBox::from_id_salt("map-axis").selected_text(tr(axes[m.axis.min(axes.len() - 1)].key)).show_ui(ui, |ui| {
            for (i, a) in axes.iter().enumerate() {
                ui.selectable_value(&mut m.axis, i, tr(a.key));
            }
        });
        ui.label(format!("{} [{}]", tr("ui-map-distance"), axes[m.axis.min(axes.len() - 1)].unit))
            .on_hover_text(tr("ui-map-distance-hint"));
        ui.add(drag(&mut m.distance).speed(0.001).range(0.0..=10.0));
        ui.label(tr("ui-map-nodes"));
        ui.add(drag(&mut m.n).range(2..=15));
        view_button(ui, model, ViewJob::Map, actions);
    });
    let Some((config, map)) = &model.views.map else { return };
    outdated_mark(ui, model, config);
    ui.weak(format!("{}: {} {}", tr("ui-map-move"), tr(axes[map.axis].key), short(map.distance)));
    let unit = axes[map.axis].unit;
    let (error_scale, error_prefix) =
        display_scale(map.error.iter().copied().filter(|e| e.is_finite()).fold(0.0, f64::max), unit);
    let torque = model.session.signals.iter().find(|s| s.quantity_key == "quantity-torque");
    for (values, key, scale, unit) in [
        (&map.torque, "ui-map-torque", 1.0, torque.map_or(String::new(), |s| s.unit.clone())),
        (&map.error, "ui-map-error", error_scale, format!("{error_prefix}{unit}")),
    ] {
        ui.label(format!("{} [{unit}]", tr(key)));
        let finite = values.iter().copied().filter(|v| v.is_finite());
        let (low, high) = finite.fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), v| (l.min(v), h.max(v)));
        let side = ui.available_width().min(300.0);
        let grid = GridMap::draw(ui, side, (map.x, map.y), map.n, |k| {
            let v = values[k];
            v.is_finite().then(|| scale_color(if high > low { (v - low) / (high - low) } else { 0.5 }))
        });
        grid.label_axes(ui, name(map.axes[0]), name(map.axes[1]));
        if let Some((i, j)) = grid.hovered() {
            let v = values[j * map.n + i];
            let shown = if v.is_finite() { short(v * scale) } else { tr("ui-map-not-made") };
            grid.response.clone().on_hover_text(format!(
                "{} {}, {} {}: {shown}",
                tr(axes[map.axes[0]].key),
                short(grid.at(map.x, i)),
                tr(axes[map.axes[1]].key),
                short(grid.at(map.y, j)),
            ));
        }
        scale_bar(ui, &short(low * scale), &short(high * scale), trail_color);
    }
    ui.weak(tr("ui-map-empty"));
}
