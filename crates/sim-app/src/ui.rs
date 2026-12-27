//! The panels around the 3D view: a bar on top with the machine, the run controls and how close the analysed
//! cycle runs each part to its limit; the setup on the left (motion, effects, parameters, config file); the tools on
//! the right (analysis and the other computations, with the check picked in the top bar); the scopes below; and the
//! view's own controls over the view. Everything shown comes from the model and the translation files; no text for
//! the user is written here.

use crate::field::Field;
use crate::ghost::Other;
use crate::stage::Quality;
use bevy_egui::egui::{
    self, Align, Checkbox, Color32, ComboBox, CornerRadius, DragValue, FontData, FontDefinitions, FontFamily, FontId,
    Frame, Grid, Label, Layout, Margin, Rect, RichText, ScrollArea, Sense, Slider, Stroke, TextEdit, TextStyle,
    TextWrapMode, Ui, vec2,
};
use egui_plot::{
    AxisHints, GridInput, GridMark, HLine, Line, LineStyle, MarkerShape, Plot, PlotPoints, PlotUi, Points, VLine,
    log_grid_spacer,
};
use sim_app::model::{Analysis, Inputs, JobRef, Model, PARTS, ScopeLine, Table, display_scale, heat_color, part_color};
use sim_app::numbers;
use sim_app::runs::{Trace, owner_slot, plot_line};
use sim_components::Command;
use sim_components::analysis::{AT_LEAST, Verdict, utilisation};
use sim_components::linear::Friction;
use sim_core::scene::MOTOR_PART;
use sim_core::{MachineEntry, Scene};
use sim_machines::{LANGUAGES, MACHINES};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use toml::Value;

mod cad;
pub mod cycle;
mod design;
pub mod export;
pub mod fmu;
pub mod inspect;
pub mod lesson;
pub mod options;
mod practice;
mod precision;
mod project;
pub mod schematic;
mod scopes;
pub use scopes::{scopes, scopes_apart};
mod search_views;
pub mod simple;

// The palette. Each colour stands for one thing, the same in the panels as in the 3D view: amber what is planned,
// cyan what is measured or travelled, red what is over its limit. Green only marks a check that passes. The neutral
// colours (panels, fields, text) follow the theme the top bar picks, dark or light; the meaning colours stay.
static LIGHT: AtomicBool = AtomicBool::new(false);

/// The neutral colour of the theme in use: `dark`, or `light` in the light theme.
fn neutral(dark: [u8; 3], light: [u8; 3]) -> Color32 {
    let [r, g, b] = if LIGHT.load(Ordering::Relaxed) { light } else { dark };
    Color32::from_rgb(r, g, b)
}

/// The panels' fill.
pub fn graphite() -> Color32 {
    neutral([36, 40, 45], [242, 243, 245])
}
/// Buttons and frames.
pub fn machined() -> Color32 {
    neutral([59, 65, 72], [212, 216, 221])
}
/// Fields and plots.
pub fn inset() -> Color32 {
    neutral([28, 31, 35], [255, 255, 255])
}
/// Text.
pub fn chalk() -> Color32 {
    neutral([214, 218, 223], [28, 32, 36])
}
/// Text that matters less.
pub fn dim() -> Color32 {
    neutral([141, 148, 156], [92, 99, 107])
}
/// A frame floating over the 3D view.
fn floating() -> Color32 {
    graphite().gamma_multiply(neutral([215; 3], [245; 3]).r() as f32 / 255.0)
}
/// A meaning colour as text on the panels: itself in the dark theme; in the light one, where amber and cyan on near
/// white are hard to read, as much darker as 4.5 to 1 against the buttons takes, in the same hue.
pub fn ink(color: Color32) -> Color32 {
    let mut ink = color;
    while LIGHT.load(Ordering::Relaxed) && contrast(ink, machined()) < 4.5 {
        ink = Color32::from_rgb(ink.r() - ink.r() / 16, ink.g() - ink.g() / 16, ink.b() - ink.b() / 16);
    }
    ink
}

/// How well one colour reads on another, 1 to 21 (WCAG 2): text needs 4.5.
pub fn contrast(a: Color32, b: Color32) -> f32 {
    let bright = |c: Color32| {
        let [r, g, b, _] = egui::Rgba::from(c).to_array();
        0.2126 * r + 0.7152 * g + 0.0722 * b + 0.05
    };
    bright(a).max(bright(b)) / bright(a).min(bright(b))
}

/// The colours that mean something and those of the axes and motors (`colours`).
struct Palette {
    planned: Color32,
    measured: Color32,
    over_limit: Color32,
    passing: Color32,
    owners: [Color32; 6],
}

static USUAL: Palette = Palette {
    planned: Color32::from_rgb(227, 179, 65),
    measured: Color32::from_rgb(76, 201, 217),
    over_limit: Color32::from_rgb(242, 124, 112),
    passing: Color32::from_rgb(109, 179, 122),
    owners: [
        Color32::from_rgb(90, 140, 235),
        Color32::from_rgb(232, 124, 186),
        Color32::from_rgb(184, 148, 242),
        Color32::from_rgb(204, 172, 132),
        Color32::from_rgb(160, 205, 250),
        Color32::from_rgb(200, 90, 200),
    ],
};

/// For the colour blind: as far apart as ten colours go, seen with all three kinds of cones or without one of them
/// (`palette_tests`).
static DISTINCT: Palette = Palette {
    planned: Color32::from_rgb(255, 192, 9),
    measured: Color32::from_rgb(68, 209, 255),
    over_limit: Color32::from_rgb(243, 104, 79),
    passing: Color32::from_rgb(185, 210, 189),
    owners: [
        Color32::from_rgb(200, 39, 246),
        Color32::from_rgb(217, 202, 139),
        Color32::from_rgb(127, 118, 111),
        Color32::from_rgb(198, 134, 178),
        Color32::from_rgb(235, 149, 45),
        Color32::from_rgb(213, 44, 182),
    ],
};

/// `DISTINCT` is in use. The 3D view's systems read it too.
static TOLD_APART: AtomicBool = AtomicBool::new(false);

fn palette() -> &'static Palette {
    if told_apart() { &DISTINCT } else { &USUAL }
}

/// What is planned.
pub fn planned() -> Color32 {
    palette().planned
}
/// What is measured or travelled.
pub fn measured() -> Color32 {
    palette().measured
}
/// What is over its limit.
pub fn over_limit() -> Color32 {
    palette().over_limit
}
/// A check that passes.
pub fn passing() -> Color32 {
    palette().passing
}
/// Messages, and the mark on a result that is not of the present config: something to look at, not a failure.
pub fn noted() -> Color32 {
    planned()
}

/// One colour per axis or motor, the same in every scope. None is amber, cyan, green or red: those mean planned,
/// measured, passing and over the limit.
/// The usual ones are each at least 24 apart (CIE76) from the others and from the reserved colours and the text colours.
pub fn colours() -> &'static [Color32; 6] {
    &palette().owners
}

/// The sign beside a verdict's colour, which says the same without it.
pub fn sign(color: Color32) -> &'static str {
    match color {
        c if c == over_limit() => "\u{2716}",
        c if c == planned() => "\u{26a0}",
        c if c == passing() => "\u{2714}",
        _ => "",
    }
}

/// The shape a line of `color` carries where colours have to be told apart without seeing them; one for each of the
/// palette's ten.
fn shape(color: Color32) -> MarkerShape {
    use MarkerShape::{Asterisk, Circle, Cross, Diamond, Down, Left, Plus, Right, Square, Up};
    if !told_apart() {
        return Circle;
    }
    let owners = colours().iter().zip([Square, Up, Down, Asterisk, Left, Right]);
    let meaning = [(planned(), Diamond), (measured(), Circle), (over_limit(), Cross), (passing(), Plus)];
    let known = meaning.into_iter().chain(owners.map(|(c, shape)| (*c, shape)));
    known.into_iter().find(|(c, _)| *c == color || ink(*c) == color).map_or(Circle, |(_, shape)| shape)
}

/// The shape a plot's key shows beside the line, where the lines carry one (`shapes`).
fn glyph(color: Color32) -> &'static str {
    use MarkerShape::{Asterisk, Circle, Cross, Diamond, Down, Left, Plus, Right, Square, Up};
    if !told_apart() || color == Color32::GRAY || color == dim() || color == chalk() {
        return "";
    }
    match shape(color) {
        Circle => "\u{25cf}",
        Diamond => "\u{25c6}",
        Square => "\u{25a0}",
        Cross => "\u{2716}",
        Plus => "\u{2795}",
        Up => "\u{25b2}",
        Down => "\u{25bc}",
        Left => "\u{25c0}",
        Right => "\u{25b6}",
        Asterisk => "\u{2731}",
    }
}

/// The palette for the colour blind is in use.
pub fn told_apart() -> bool {
    TOLD_APART.load(Ordering::Relaxed)
}

/// Puts the shape of `color` on some points of a line drawn in it, with the palette for the colour blind.
pub fn shapes(plot: &mut PlotUi<'_>, points: &[[f64; 2]], color: Color32) {
    const MARKS: usize = 7;
    if !told_apart() || points.is_empty() {
        return;
    }
    // Each colour's at places of its own, so that lines on top of each other show all of theirs.
    let nth = colours().iter().position(|c| *c == color || ink(*c) == color).unwrap_or(6) as f64 / 7.0;
    let at = |k: usize| points[((k as f64 + nth) / MARKS as f64 * points.len() as f64) as usize % points.len()];
    let marks: Vec<[f64; 2]> = (0..MARKS.min(points.len())).map(at).collect();
    plot.points(Points::new("", marks).color(color).shape(shape(color)).radius(4.0).allow_hover(false));
}

/// How large the text is, 1 as made (`apply_theme`).
static SIZE: AtomicU32 = AtomicU32::new(1.0f32.to_bits());

/// `points` of text or room for it, at the size the user picked.
pub fn sized(points: f32) -> f32 {
    points * f32::from_bits(SIZE.load(Ordering::Relaxed))
}

/// The look of every panel: the palette above, Atkinson Hyperlegible Next (made so that 1, l and I and 0 and O
/// cannot be mixed up, which matters in tables of article numbers and values) and a calm spacing.
pub fn apply_theme(ctx: &egui::Context, panels: PanelState) {
    let light = panels.light;
    LIGHT.store(light, Ordering::Relaxed);
    TOLD_APART.store(panels.distinct, Ordering::Relaxed);
    SIZE.store(panels.text_size().to_bits(), Ordering::Relaxed);
    let mut fonts = FontDefinitions::default();
    fonts.font_data.insert("atkinson".into(), Arc::new(FontData::from_static(sim_app::FONT)));
    // One family for everything, numbers in fields and tables too.
    for family in [FontFamily::Proportional, FontFamily::Monospace] {
        fonts.families.entry(family).or_default().insert(0, "atkinson".into());
    }
    // The shapes and arrows the other fonts lack.
    let others = fonts.families.get(&FontFamily::Monospace).cloned().unwrap_or_default();
    fonts.families.entry(FontFamily::Proportional).or_default().extend(others);
    ctx.set_fonts(fonts);

    let mut style = (*ctx.global_style()).clone();
    style.text_styles = [
        (TextStyle::Heading, FontId::proportional(sized(17.0))),
        (TextStyle::Body, FontId::proportional(sized(14.0))),
        (TextStyle::Button, FontId::proportional(sized(14.0))),
        (TextStyle::Small, FontId::proportional(sized(11.5))),
        (TextStyle::Monospace, FontId::monospace(sized(14.0))),
    ]
    .into();
    // What stands in a field reads as its language writes it (`numbers::parse` reads both marks).
    style.number_formatter = egui::style::NumberFormatter::new(|value, decimals| {
        numbers::shown(&egui::emath::format_with_decimals_in_range(value, decimals))
    });
    let icons = egui::Spacing::default();
    style.spacing.interact_size = icons.interact_size * vec2(1.0, sized(1.0).max(1.0));
    (style.spacing.icon_width, style.spacing.icon_width_inner) =
        (sized(icons.icon_width), sized(icons.icon_width_inner));
    style.spacing.item_spacing = vec2(8.0, 6.0);
    style.spacing.button_padding = vec2(8.0, 3.0);
    style.spacing.indent = 14.0;
    let v = &mut style.visuals;
    *v = if light { egui::Visuals::light() } else { egui::Visuals::dark() };
    (v.panel_fill, v.window_fill, v.extreme_bg_color, v.faint_bg_color) =
        (graphite(), graphite(), inset(), neutral([42, 46, 52], [234, 236, 239]));
    (v.hyperlink_color, v.warn_fg_color, v.error_fg_color) = (ink(planned()), ink(planned()), ink(over_limit()));
    let selected = neutral([48, 84, 93], [190, 226, 232]);
    v.selection.bg_fill = selected;
    v.selection.stroke = Stroke::new(1.0, neutral([110, 214, 228], [0, 78, 92]));
    v.window_stroke = Stroke::new(1.0, machined());
    let w = &mut v.widgets;
    w.noninteractive.bg_stroke = Stroke::new(1.0, machined());
    w.noninteractive.fg_stroke = Stroke::new(1.0, chalk());
    (w.inactive.bg_fill, w.inactive.weak_bg_fill) = (machined(), machined());
    w.inactive.fg_stroke = Stroke::new(1.0, chalk());
    // An empty check box on a light panel is told by its edge alone.
    w.inactive.bg_stroke = if light { Stroke::new(1.0, Color32::from_rgb(122, 129, 137)) } else { Stroke::NONE };
    let hovered = neutral([74, 81, 90], [196, 201, 207]);
    (w.hovered.bg_fill, w.hovered.weak_bg_fill) = (hovered, hovered);
    w.hovered.bg_stroke = Stroke::new(1.0, dim());
    let active = neutral([52, 92, 100], [170, 214, 222]);
    (w.active.bg_fill, w.active.weak_bg_fill) = (active, active);
    // What has the keyboard is drawn like this too: wide enough to find.
    w.active.bg_stroke = Stroke::new(2.0, measured());
    for state in [&mut w.noninteractive, &mut w.inactive, &mut w.hovered, &mut w.active, &mut w.open] {
        state.corner_radius = CornerRadius::same(3);
    }
    ctx.set_global_style(style);
}

/// What the 3D view draws besides the parts. Kept by the window, not the model.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Overlays {
    /// Parts drawn from CAD meshes see-through, to show the belt and pulleys inside them.
    pub xray: bool,
    /// The machine's force arrows (`Scene::arrows`).
    pub forces: bool,
    pub engagement: bool,
    pub axial: bool,
    pub explode: Option<crate::mechanism::Explode>,
    /// Where the plan has the tool, with the way to the tool drawn as many times longer as the deflections.
    pub planned: bool,
    /// Each part coloured by how close the analysed cycle runs it to its limits (`part_load`).
    pub load: bool,
    /// The machine swinging in its mode in place of the live state, which waits (`session::mode_scene`).
    pub mode: bool,
    /// What the travelled path is coloured by.
    pub trail: TrailColor,
    /// The travelled path drawn from the plan with its gap to it as many times larger as the deflections, and the
    /// gap as a line every few centimetres.
    pub tube: bool,
    /// A small picture from in front of the tool, in the view's corner.
    pub tool_view: bool,
    /// Oblique, front, right or top. Always drawn from the same scene.
    pub inset_view: u8,
    /// Hold a complex mode at its exact phase in degrees.
    pub mode_phase: Option<f64>,
    /// Signed offset of the cutting plane from the moving tool, metres.
    pub section_offset: Option<f64>,
    /// What the motors can do at the tool, as a body around it (`Model::ability`).
    pub ability: Option<sim_components::ability::Quantity>,
    /// The top of the travelled path's colour scale, fixed by the user in SI units (m/s or m); `None`: the highest
    /// value along the path.
    pub scale: Option<f64>,
    /// The error the path may have, in m: points further off the plan are drawn red, and the scale marks it.
    pub tolerance: Option<f64>,
    /// All rows of the view's controls, not only the first; kept in the settings.
    pub controls: bool,
    /// The machine's x, y and z axes (red, green, blue) in a corner of the view, as the camera sees them.
    pub triad: bool,
    /// A grid on the floor with its spacing written (`nice_spacing`): a scale to read sizes by.
    pub grid: bool,
    /// Each axis's travel limits as a line in the scene where the machine maps its axes into it (`Session::travel`).
    pub travel: bool,
    /// The camera without perspective: parallel lines stay parallel and sizes do not shrink with distance.
    pub ortho: bool,
    /// The camera turns slowly round the machine by itself.
    pub turntable: bool,
    /// What is cut away of the machine (`section`).
    pub section: Option<crate::section::Section>,
    /// The camera goes with the tool.
    pub follow: bool,
    /// All the places the tool reaches, as a see-through body (`Model::reach`).
    pub reach: bool,
    /// How long the window's frames take, as a table under the view's controls (`frames::show`).
    pub frames: bool,
    /// How much the view asks of the graphics card.
    pub quality: Quality,
    pub adaptive: bool,
    /// Moving parts are blurred as by an open shutter, and teeth and threads too fast to follow drawn as their mean (`motion`).
    pub blur: bool,
    /// The edges are smoothed over the last pictures (TAA) and not within one.
    pub steady: bool,
    /// Ray traced as it runs, where the graphics card can (`live`).
    pub rays: bool,
    /// What of the parts' insides their colour shows, and how far its scale goes, Pa or K.
    pub field: Field,
    pub field_top: f32,
    /// What stands round the machine to be seen with it; kept in the settings.
    pub around: crate::hall::Surroundings,
}

impl Overlays {
    /// Whether the edges can be smoothed over time: the motion of every pixel is worked out from the picture, for which low
    /// quality spares nothing and which goes without parallel lines of sight.
    pub fn can_steady(&self) -> bool {
        !self.ortho && self.quality != Quality::Low
    }

    /// The machine alone, without what is written and drawn around it.
    pub fn unmarked(self) -> Self {
        Self {
            forces: false,
            engagement: false,
            axial: false,
            explode: None,
            planned: false,
            trail: TrailColor::Plain,
            tube: false,
            ability: None,
            triad: false,
            grid: false,
            travel: false,
            reach: false,
            ..self
        }
    }
}

/// The grid's spacing in m: 1, 2 or 5 times a power of ten, the one that gives about ten cells across `width`.
pub fn nice_spacing(width: f32) -> f32 {
    let raw = (width / 10.0).max(1e-4);
    let decade = 10f32.powf(raw.log10().floor());
    let step = [1.0, 2.0, 5.0, 10.0].into_iter().find(|s| s * decade >= raw * 0.9).unwrap_or(10.0);
    step * decade
}

/// What the travelled path is coloured by: cyan as everything travelled, or by a value along it (`trail_color`).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub enum TrailColor {
    #[default]
    Plain,
    Speed,
    FollowingError,
}

/// The scale the travelled path is coloured by, low (0) to high (1): dark blue through violet and pink to a light
/// rose. Sequential, and none of the palette's meaning colours (amber, cyan, green, red).
pub fn trail_color(f: f32) -> [f32; 3] {
    const STOPS: [[f32; 3]; 4] = [[0.16, 0.2, 0.55], [0.5, 0.25, 0.7], [0.88, 0.4, 0.68], [1.0, 0.88, 0.9]];
    let at = f.clamp(0.0, 1.0) * (STOPS.len() - 1) as f32;
    let (i, t) = ((at as usize).min(STOPS.len() - 2), at - (at as usize).min(STOPS.len() - 2) as f32);
    [0, 1, 2].map(|c| STOPS[i][c] + (STOPS[i + 1][c] - STOPS[i][c]) * t)
}

/// The ends of the travelled path's colour scale: from the lowest value along it to the highest, or from 0 to the
/// top the user fixed (`Overlays::scale`).
pub fn trail_scale(overlays: Overlays, range: (f64, f64)) -> (f64, f64) {
    overlays.scale.map_or(range, |top| (0.0, top))
}

/// What the view's controls show besides the overlays, which the window works out.
pub struct ViewInfo<'a> {
    /// The machine tells a mode to show.
    pub has_mode: bool,
    /// The graphics card can trace rays.
    pub can_trace: bool,
    /// The lowest and highest value the travelled path is coloured by, in SI units.
    pub range: Option<(f64, f64)>,
    /// The run compared beside the machine's: whether it runs, and what it has otherwise.
    pub compare: (bool, &'a Other),
    /// That run is being started.
    pub starting: bool,
    /// The view is being recorded (`sim_app::video`).
    pub recording: bool,
    /// The names of the views saved of this machine.
    pub saved: Vec<&'a str>,
    /// The picture or film being made of it.
    pub shooting: &'a crate::shoot::Shooting,
    /// The time shown, `None` live (`Timeline::time`).
    pub time: Option<f64>,
    pub looked: inspect::Looked<'a>,
    pub panels: PanelState,
}

/// Which of the tool's abilities the view shows (`Overlays::ability`), with its values along x, y and z and in words.
fn ability_row(ui: &mut Ui, model: &Model, overlays: Overlays, time: Option<f64>, actions: &mut Vec<Action>) {
    use sim_components::ability::{Quantity, words};
    let tr = |key: &str| model.tr.tr(key).to_string();
    let mut shown = overlays;
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("ui-view-ability")).on_hover_text(tr("ui-view-ability-hint"));
        ui.radio_value(&mut shown.ability, None, tr("ui-view-ability-off"));
        for quantity in Quantity::ALL {
            ui.radio_value(&mut shown.ability, Some(quantity), tr(quantity.key()));
        }
    });
    if shown != overlays {
        actions.push(Action::Overlays(shown));
    }
    let Some(quantity) = overlays.ability else { return };
    let Some(ability) = model.ability(time, quantity) else {
        ui.weak(tr("ability-none"));
        return;
    };
    let body = &ability.1;
    let most = body.along.iter().copied().fold(0.0, f64::max);
    let (scale, unit) = display_scale(most, quantity.unit());
    let ways = ["x", "y", "z"].iter().zip(body.along).filter(|(_, v)| *v > 0.0);
    let ways: Vec<String> = ways.map(|(way, v)| format!("{way} {}", number(v * scale))).collect();
    ui.label(format!("{} {unit}", ways.join(", ")));
    words(&model.tr, quantity, body).into_iter().for_each(|line| {
        ui.weak(numbers::shown(&line));
    });
}

/// The timeline under the 3D view: which of the recorded scenes the view draws, and whether they replay.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Timeline {
    /// The simulated time shown, in s; `None` for the newest scene, live.
    pub time: Option<f64>,
    pub playing: bool,
    /// Simulated seconds replayed per second.
    pub speed: f64,
}

impl Default for Timeline {
    fn default() -> Self {
        Self { time: None, playing: false, speed: 1.0 }
    }
}

impl Timeline {
    /// Replay started or stopped. Started live or at the end, it starts from the oldest scene of `span`, as there is
    /// nothing after the newest to replay.
    pub fn toggled(self, span: (f64, f64)) -> Self {
        if self.playing {
            return Self { playing: false, ..self };
        }
        let time = self.time.filter(|t| *t < span.1).unwrap_or(span.0);
        Self { time: Some(time), playing: true, ..self }
    }
}

/// The tabs of the setup panel on the left.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub enum SetupTab {
    #[default]
    Motion,
    Effects,
    Parameters,
    Config,
}

/// The tabs of the tools panel on the right: one per computation, each showing its inputs and results.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub enum ToolTab {
    #[default]
    Cycle,
    EffectViews,
    Search,
    /// "Why?", the best order and place, and a machine for a task (`design`).
    Design,
    /// A customer's project: variants beside requirements, and the offer (`project`).
    Project,
    /// Safety distance, cabinet, measuring runs and calibration (`practice`).
    Practice,
    /// A machine from a CAD file (`cad`).
    Cad,
    Path,
    Trace,
    Sweep,
    Tuning,
    /// The runs kept for comparing, and their key figures side by side.
    Runs,
    /// Torque and error views of the reference run (`views`).
    Views,
    /// Bode and Nyquist plots of each motor's velocity loop (`loop_view`).
    Loop,
}

/// What the window keeps for the panels between frames.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct PanelState {
    pub setup: SetupTab,
    pub tools: ToolTab,
    /// The check picked in the top bar, shown at the top of the tools panel.
    pub check: Option<&'static str>,
    /// The part clicked in the 3D view: its id and how many parts of that id come before it in the scene.
    pub part: Option<(&'static str, usize)>,
    /// The bottom panel shows the kept runs (`Model::run_plots`) in place of the live scopes.
    pub runs_view: bool,
    /// The plots of the bottom panel are in a window of their own (`plots_window`).
    pub apart: bool,
    /// The fields of the user's formulas are open over the scopes.
    pub formulas: bool,
    /// A click in the 3D view adds a target to the cycle (`Model::place_waypoint`) in place of picking a part.
    pub place: bool,
    /// With `place`: the target the next click's is added after; `None`: at the end.
    pub place_after: Option<usize>,
    /// The segment of the cycle whose values are open under its bars (`cycle::bars`).
    pub segment: Option<usize>,
    /// The light theme in place of the dark one.
    pub light: bool,
    /// The palette for the colour blind (`DISTINCT`), with a shape on each line.
    pub distinct: bool,
    /// How large the text is where the user picked it (`text_size`).
    pub text: Option<f32>,
    /// The machine's sound (`sound`), and how loud where the user picked it (`volume`).
    pub sound: bool,
    pub loud: Option<f32>,
    /// The view is recorded at the higher of `video::RATES`.
    pub smooth_video: bool,
    /// The settings or the help, open over everything.
    pub over: Option<Over>,
    /// The simple mode in place of the expert's panels, and what it keeps (`simple::Look`).
    pub simple: bool,
    pub look: simple::Look,
}

impl PanelState {
    pub fn text_size(self) -> f32 {
        self.text.unwrap_or(1.0).clamp(0.5, 3.0)
    }

    pub fn volume(self) -> f32 {
        self.loud.unwrap_or(0.5).clamp(0.0, 1.0)
    }

    /// Whether `other` is drawn with the same fonts and colours (`apply_theme`).
    pub fn looks_like(self, other: Self) -> bool {
        (self.light, self.distinct, self.text_size()) == (other.light, other.distinct, other.text_size())
    }
}

/// What is open over the panels (`options`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Over {
    Options,
    Help,
    /// A picture or a film of the view (`export`).
    Export,
}

/// What the user did this frame. Collected while drawing, applied afterwards.
#[allow(clippy::large_enum_variant)] // a few per frame at most, applied and dropped
#[derive(Debug)]
pub enum Action {
    Machine(&'static MachineEntry),
    /// Make and open the machine the "New machine" dialog describes (`Model::new_machine`).
    NewMachine,
    /// A change of the schematic (`Model::draw`).
    Draw(sim_app::model::Draw),
    /// An axis saved to a file by `SaveAssembly`, asked for and put on a body (the frame), level or standing up.
    OpenAssembly(Option<String>, bool),
    /// An axis with everything that makes it one, to a file.
    SaveAssembly(String),
    Language(&'static str),
    Pause(bool),
    Speed(f64),
    /// Camera yaw and pitch in degrees.
    View(f32, f32),
    /// Where the camera stands is kept by a name (empty: a number); the so-many-th view of the machine is shown, forgotten.
    SaveView(String),
    ShowView(usize),
    ForgetView(usize),
    Overlays(Overlays),
    /// Which parts are drawn (`shown`); the one picked hidden, or the only one shown.
    Shown(crate::shown::Shown),
    HidePicked,
    IsolatePicked,
    /// The measuring tool taken, with what was picked, or put away (`measure`).
    Measure(Option<crate::measure::Measure>),
    /// The section on or off, by key.
    Section,
    /// Start or stop recording the view.
    Record(bool),
    /// The dialog for a picture or film (`export`).
    Shoot(export::Export),
    /// The CAD file the picked part is drawn from.
    CadPart(crate::cad_files::CadPick),
    /// The timeline was scrubbed, replayed, stopped or sent live.
    Timeline(Timeline),
    /// One recorded scene on (`true`) or back.
    Step(bool),
    /// How many times larger the deflections are drawn.
    Exaggeration(f64),
    /// The run beside the machine's: on or off, and what it has otherwise.
    Compare(bool, Other),
    /// The system's dialog asks for the config file it has.
    CompareFile,
    Panels(PanelState),
    /// The scopes' cursors put somewhere, or away; the user's formulas as they are now.
    Cursors(Option<[f64; 2]>),
    Formulas(Vec<sim_app::formula::Formula>),
    Target(usize, f64),
    Command(Command),
    Param(String, Value),
    /// The obstacles of the config, as the editor now has them; a new one beside the tool.
    Obstacles(Vec<sim_app::model::ObstacleEntry>),
    AddObstacle,
    RemoveObstacle(usize),
    /// The faults of the config, as the panel now has them; a new one of a part and kind; one taken out.
    Faults(Vec<sim_app::model::FaultEntry>),
    AddFault(String, String),
    DiagnoseFaults,
    RemoveFault(usize),
    RemoveWaypoint(usize),
    /// The cycle's segments, as its bars now have them; the edit a drag repeats (`Model::write_segments`).
    Segments(Vec<Value>, Option<String>),
    /// Look for a way round the obstacles (`Model::find_route`), take it (`apply_route`) or drop what was found.
    FindRoute,
    ApplyRoute,
    DiscardRoute,
    Scope(usize, bool),
    /// Seconds of history the scopes show.
    Window(f64),
    Freeze(bool),
    Export,
    /// A plot goes to a file a dialog asks for: as a PNG picture of `Rect` on the screen (`true`) or as SVG.
    SavePlot(bool, sim_components::report::Plot, Rect),
    /// The units speeds and lengths are shown in.
    Units(sim_app::runs::Units),
    /// The scopes' window, or the ghost run's, is kept as a run.
    KeepLive,
    KeepGhost,
    /// The cycle of the config with `Inputs::run_set` and `run_file` is recorded as a run.
    RecordRun,
    /// A kept run is shown or hidden, made the reference, or forgotten.
    RunShown(usize, bool),
    RunReference(usize),
    RemoveRun(usize),
    /// The overlay of the replayed trace goes to a CSV file.
    ExportOverlay,
    /// The sizing report goes to a file the system's dialog asks for.
    ExportReport,
    ExportCad,
    /// The machine or its cycle for MuJoCo, ROS 2 or a robot (`sim_components::export`).
    ExportFor,
    /// The "Export FMU" dialog opens; what it describes goes to a file the system's dialog asks for.
    OpenFmu,
    ExportFmu(sim_app::model::Package),
    /// The mechanics as a linear model at the start pose, with or without friction.
    ExportLinear(Friction),
    TuningAxis(usize),
    RunTuning,
    CloseTuning,
    Loop(crate::loop_view::LoopAction),
    /// What the search, path and trace fields hold after an edit.
    Inputs(Inputs),
    RunAnalysis(Analysis),
    /// A background job is stopped.
    Cancel(JobRef),
    ApplyOptimised,
    /// A row of the motor search goes into the config.
    UseCandidate(usize),
    /// One of the search tab's other computations, or the path tab's move maps (`sim_app::search_views`).
    RunView(sim_app::search_views::ViewJob),
    /// A change of "why?", the best order or place goes into the config; a proposal is opened as the machine shown.
    TakeOver(sim_app::design::TakeOver),
    Project(sim_app::project::ProjectAction),
    Practice(sim_app::practice::PracticeAction),
    Cad(sim_app::cad::CadAction),
    /// The 3D view plays the recorded line, or shows the machine again.
    ShowLine(bool),
    /// Where the recorded line's replay stands, and whether it plays.
    PlayLine(f64, bool),
    /// The config file field: open it, or save the config to it; with `true`, a file dialog asks for the file first.
    OpenConfig(bool),
    SaveConfig(bool),
    /// The config goes to the file it was last opened from or saved to, or the dialog's where there is none.
    Save,
    /// The folders the app writes to, and the draft of a run that crashed.
    Folder(crate::desk::FolderAction),
    Draft(crate::desk::DraftAnswer),
    /// The typed part names go into the config.
    ApplyParts,
    /// The parameter panel's typed "path = value" goes into the config.
    SetValue,
    CloseAnalysis,
    Clear(Analysis),
    ClearMessages,
    /// The config's last edit is taken back, or done again.
    Undo,
    Redo,
    /// The unsaved-edits question was answered.
    Answer(Answer),
    /// The mode list is found at the pose the machine stands at (`Model::find_modes`), and one of its modes shown
    /// swinging in the 3D view, or the machine's own again.
    FindModes,
    PickMode(Option<usize>),
    /// The cycle is run with each bounded value at its bounds, for the bands over its traces (`Model::trace_bands`).
    TraceBands,
    /// The simple mode: a slider of the machine's offer at a value, one of its faults put in (`true`) or taken out, the
    /// machine started anew and judged, and the search for a setting that passes.
    Dial(usize, f64),
    Broken(usize, bool),
    StartSimple,
    MakeItWork,
    /// A lesson started, or the one under way ended (`None`); its step shown; its goal's value.
    Lesson(Option<usize>),
    LessonStep(usize),
    LessonValue(f64),
}

impl Action {
    /// Whether it sets the machine shown, or a computation about it, going. A stop does not.
    pub fn starts(&self) -> bool {
        use sim_app::cad::CadAction;
        match self {
            Action::Command(command) => !matches!(command, Command::Stop | Command::Disable | Command::Halt(_)),
            Action::Target(..)
            | Action::Compare(true, _)
            | Action::CompareFile
            | Action::FindRoute
            | Action::DiagnoseFaults
            | Action::RunTuning
            | Action::RunAnalysis(_)
            | Action::RunView(_)
            | Action::FindModes
            | Action::TraceBands
            | Action::Loop(crate::loop_view::LoopAction::Run)
            | Action::Project(_)
            | Action::Cad(CadAction::Pick | CadAction::Build)
            | Action::StartSimple
            | Action::MakeItWork => true,
            _ => false,
        }
    }
}

/// How much of its limit a check uses (`analysis::utilisation`): 1 is at the limit, above 1 over it. `None` where
/// the share says nothing: a limit of 0 (a failing check is then simply over, `INFINITY`; a passing one has used
/// none of it), or a check whose result is not its value against its limit (the DC link's energy passes as long as
/// the chopper copes, whatever it is against the capacitors' room).
fn usage(v: &Verdict) -> Option<f64> {
    // shortcut: named, as `Verdict` does not say how it judges. At its limit the chopper holds the voltage, so a
    // share there only says that the resistor took over. Upgrade when verdicts carry how they judge.
    if v.check == "dc-link-energy" {
        return None;
    }
    if v.limit == 0.0 {
        return Some(if v.ok { 0.0 } else { f64::INFINITY });
    }
    let share = utilisation(v);
    // "belt-least-tension" passes only above its limit, the others at it too.
    let judged_by_share = v.ok == if v.check == "belt-least-tension" { share < 1.0 } else { share <= 1.0 };
    // Infinitely far over (`utilisation`: an at-least check at or below zero) is a full gauge, as a limit of 0 failed.
    (share >= 0.0 && judged_by_share && (share.is_finite() || !v.ok)).then_some(share)
}

/// Per check of the analysed cycle, its worst motor: (check, share or `None`, passes), failed ones first, then the
/// tightest. A check with no share (see `usage`) counts in the summary but gets no gauge.
fn margins(model: &Model) -> Vec<(&'static str, Option<f64>, bool)> {
    let Some((_, verdicts, _)) = &model.cycle_report else { return Vec::new() };
    let mut worst: Vec<(&'static str, Option<f64>, bool)> = Vec::new();
    for v in verdicts {
        let used = usage(v);
        match worst.iter_mut().find(|w| w.0 == v.check) {
            Some(w) => (w.1, w.2) = (w.1.zip(used).map(|(a, b)| a.max(b)), w.2 && v.ok),
            None => worst.push((v.check, used, v.ok)),
        }
    }
    let key = |share: Option<f64>| share.unwrap_or(-1.0);
    worst.sort_by(|a, b| a.2.cmp(&b.2).then(key(b.1).total_cmp(&key(a.1))));
    worst
}

/// A share as the gauges write it: a percentage, or "over" for a check over a limit of 0.
fn share_text(model: &Model, used: f64, passes: bool) -> String {
    match used {
        u if !u.is_finite() => model.tr.tr("ui-verdict-over").to_string(),
        // A failing check that rounds to 100 is over it, not at it.
        u if !passes && (u * 100.0).round() == 100.0 => "> 100 %".into(),
        u => format!("{:.0} {}", u * 100.0, "%"),
    }
}

/// `share_text` behind the sign of its colour.
fn marked_share(model: &Model, used: f64, passes: bool) -> String {
    format!("{} {}", sign(margin_color(used, passes)), share_text(model, used, passes))
}

/// A check's colour: red over its limit, amber within a tenth of it, green with room.
fn margin_color(used: f64, passes: bool) -> Color32 {
    if !passes {
        over_limit()
    } else if used > 0.9 {
        planned()
    } else {
        passing()
    }
}

/// How much of the limit a check uses, as a bar: the share filled, coloured by the margin left.
fn gauge_bar(ui: &mut Ui, width: f32, used: f64, passes: bool) {
    let (rect, _) = ui.allocate_exact_size(vec2(width, 5.0), Sense::hover());
    let painter = ui.painter();
    painter.rect_filled(rect, 2.0, inset());
    let filled = Rect::from_min_size(rect.min, vec2(rect.width() * used.clamp(0.0, 1.0) as f32, rect.height()));
    painter.rect_filled(filled, 2.0, margin_color(used, passes));
}

/// Whether verdict `v` concerns the part `id`, the `nth` part of that id in the scene: a motor's and its drive's
/// checks its motor housing, a gearbox's or pulley's that of its motor, the belt's every strip and tooth, the
/// guides' the carriage and the Z axis.
/// shortcut: relies on the scene's part ids, and on the k-th "motor", "gearbox" and "pulley" being motor k's as
/// `scene::drive_unit` draws them; a machine without such parts gets no load colours. Upgrade to the machine naming
/// the parts each check concerns when one has no such parts.
pub fn concerns(v: &Verdict, id: &str, nth: usize) -> bool {
    // A check of no particular motor concerns that part of every motor.
    let motor = v.motor.is_none_or(|k| k == nth);
    let is = |prefix: &str| v.check.starts_with(prefix);
    if is("motor-") || is("drive-") {
        id == MOTOR_PART && motor
    } else if is("gearbox-") {
        id == "gearbox" && motor
    } else if is("pulley-") {
        id == "pulley" && motor
    } else if is("belt-") {
        id == "belt" || id == "belt-tooth"
    } else if is("guide-") {
        id == "carriage" || id == "z-axis"
    } else {
        false
    }
}

/// The colour of a part in the load view: that of the gauge (`margin_color`) of the tightest check of the analysed
/// cycle that concerns it (`concerns`). `None` where none does, or none is judged by its share (`usage`).
pub fn load_color(model: &Model, id: &str, nth: usize) -> Option<Color32> {
    load(model, id, nth).map(|(used, passes)| margin_color(used, passes))
}

/// What is written at a part `load_color` shows close to its limit or over it: the sign and the share.
pub fn load_text(model: &Model, id: &str, nth: usize) -> Option<String> {
    let (used, passes) = load(model, id, nth)?;
    (margin_color(used, passes) != passing()).then(|| marked_share(model, used, passes))
}

fn load(model: &Model, id: &str, nth: usize) -> Option<(f64, bool)> {
    let (_, verdicts, _) = model.cycle_report.as_ref()?;
    let shares = verdicts.iter().filter(|v| concerns(v, id, nth)).filter_map(|v| Some((usage(v)?, v.ok)));
    shares.reduce(|a, b| (a.0.max(b.0), a.1 && b.1))
}

/// The speeds the slider offers, as multiples of real time. The session takes up to 100, but does at most 50 ms of
/// simulated time per pass of its loop and drops what a slow machine owes, so that it falls behind and does not
/// pile up work, so a speed is a request that a slow computer or a heavy machine model meets only in part. Ten is a
/// limit chosen, not one measured.
pub const SPEEDS: std::ops::RangeInclusive<f64> = 0.01..=10.0;

/// The language of the window.
fn language(ui: &mut Ui, model: &Model, actions: &mut Vec<Action>) {
    let name = |lang: &str| model.tr.tr(&format!("lang-{lang}")).to_string();
    let list = ComboBox::from_id_salt("language").width(90.0).selected_text(name(model.lang));
    let list = list.show_ui(ui, |ui| {
        for lang in LANGUAGES {
            if ui.selectable_label(*lang == model.lang, name(lang)).clicked() {
                actions.push(Action::Language(lang));
            }
        }
    });
    named(list.response, model.tr.tr("ui-language"));
}

/// While the view is recorded, a sign of it and its Stop button.
fn recording_sign(ui: &mut Ui, model: &Model, recording: bool, actions: &mut Vec<Action>) {
    if recording {
        ui.separator();
        ui.label(RichText::new(model.tr.tr("ui-recording")).color(ink(over_limit())).strong());
        if ui.button(model.tr.tr("ui-recording-stop")).clicked() {
            actions.push(Action::Record(false));
        }
    }
}

/// The bar on top: machine and language, run and speed, the open config file, and how close the analysed cycle
/// runs each part to its limit, the tightest checks as gauges. A gauge opens its check in the tools panel. While the
/// view is `recording`, a sign of it and its Stop button, out of the frames (the view's own controls are hidden then).
pub fn top_bar(ui: &mut Ui, model: &Model, panels: PanelState, recording: bool, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    ui.horizontal_centered(|ui| {
        simple::mode_switch(ui, model, panels, actions);
        options::buttons(ui, model, panels, actions);
        let list = ComboBox::from_id_salt("machine")
            .selected_text(RichText::new(tr(model.entry.key)).strong())
            .show_ui(ui, |ui| {
                for entry in MACHINES {
                    if ui.selectable_label(entry.id == model.entry.id, tr(entry.key)).clicked() {
                        actions.push(Action::Machine(entry));
                    }
                }
            });
        named(list.response, &tr("ui-machine"));
        language(ui, model, actions);
        ui.separator();
        if ui.button(tr(if model.paused { "ui-resume" } else { "ui-pause" })).clicked() {
            actions.push(Action::Pause(!model.paused));
        }
        let mut speed = model.speed;
        ui.spacing_mut().slider_width = 90.0;
        if ui.add(slide(&mut speed, SPEEDS).logarithmic(true).text(tr("ui-speed"))).changed() {
            actions.push(Action::Speed(speed));
        }
        ui.separator();
        // One choice of units for every plot and table; and the theme.
        let mut units = model.units;
        ui.checkbox(&mut units.rpm, tr("ui-units-rpm")).on_hover_text(tr("ui-units-rpm-hint"));
        ui.checkbox(&mut units.mm, tr("ui-units-mm")).on_hover_text(tr("ui-units-mm-hint"));
        if units != model.units {
            actions.push(Action::Units(units));
        }
        let mut light = panels.light;
        if ui.checkbox(&mut light, tr("ui-theme-light")).changed() {
            actions.push(Action::Panels(PanelState { light, ..panels }));
        }
        recording_sign(ui, model, recording, actions);
        catching_up(ui, model, actions);
        if let Some(name) = std::path::Path::new(&model.file).file_name() {
            ui.separator();
            ui.label(RichText::new(name.to_string_lossy()).color(dim())).on_hover_text(&model.file);
        }
        ui.separator();

        let checks = margins(model);
        job_bar(ui, model, JobRef::Analysis(Analysis::Cycle), 50.0, actions);
        if checks.is_empty() {
            if !model.running(Analysis::Cycle) && ui.button(tr("ui-analysis-run-cycle")).clicked() {
                actions.push(Action::RunAnalysis(Analysis::Cycle));
                actions.push(Action::Panels(PanelState { tools: ToolTab::Cycle, ..panels }));
            }
            // Cut to the bar with the whole of it on hover: in German at 1280 pixels it ran out of the window.
            ui.add(Label::new(RichText::new(tr("ui-verdicts-none")).color(dim())).truncate());
            return;
        }
        let failed = checks.iter().filter(|c| !c.2).count();
        let count = |key: &str, n: usize| {
            if n == 1 { model.tr.tr(&format!("{key}-one")).to_string() } else { model.tr.tr_arg(key, &n.to_string()) }
        };
        // Never "all pass" where a check was not judged, fails within the bounds or passes by less than the numerical
        // error (`marks::Counts`): those are said, the last two in amber.
        let (summary, color) = match model.cycle_marks.as_ref().map(|m| m.counts) {
            Some(c) if !c.clean() => (
                c.text(&model.tr),
                if c.fail > 0 {
                    over_limit()
                } else if c.fail_within_bounds + c.undecided > 0 {
                    noted()
                } else {
                    passing()
                },
            ),
            _ if failed == 0 => (count("ui-verdicts-pass", checks.len()), passing()),
            _ => (count("ui-verdicts-fail", failed), over_limit()),
        };
        let all = ui
            .add(
                egui::Button::new(RichText::new(format!("{} {summary}", sign(color))).color(ink(color)).strong())
                    .frame(false),
            )
            .on_hover_text(tr("ui-verdicts-all-hint"));
        if all.clicked() {
            actions.push(Action::Panels(PanelState { tools: ToolTab::Cycle, check: None, ..panels }));
        }
        if model.outdated(Analysis::Cycle) {
            ui.label(RichText::new(tr("ui-analysis-outdated")).color(ink(noted())));
        }
        // As many of the tightest checks as there is room for, each a name over its bar.
        let room = ((ui.available_width() - 8.0) / 178.0).floor().max(0.0) as usize;
        for (check, used, passes) in
            checks.iter().filter_map(|&(check, used, passes)| Some((check, used?, passes))).take(room)
        {
            let name = tr(&model.check_key(check, None));
            let picked = panels.check == Some(check);
            let frame = Frame::new()
                .inner_margin(Margin::symmetric(6, 3))
                .corner_radius(3)
                .fill(if picked { neutral([48, 53, 60], [226, 229, 233]) } else { Color32::TRANSPARENT })
                .stroke(if picked { Stroke::new(1.0, measured()) } else { Stroke::NONE });
            let response = frame
                .show(ui, |ui| {
                    ui.set_width(158.0);
                    ui.vertical(|ui| {
                        ui.spacing_mut().item_spacing.y = 3.0;
                        ui.horizontal(|ui| {
                            ui.add(
                                Label::new(RichText::new(&name).small().color(chalk())).truncate().selectable(false),
                            );
                        });
                        ui.horizontal(|ui| {
                            gauge_bar(ui, 112.0, used, passes);
                            ui.label(
                                RichText::new(marked_share(model, used, passes))
                                    .small()
                                    .color(ink(margin_color(used, passes))),
                            );
                        });
                    });
                })
                .response
                .interact(Sense::click())
                .on_hover_text(format!("{name}\n{}", tr("ui-verdicts-gauge-hint")));
            if response.clicked() {
                let check = if picked { None } else { Some(check) };
                actions.push(Action::Panels(PanelState { tools: ToolTab::Cycle, check, ..panels }));
            }
        }
    });
}

/// The views the user saved of this machine: each shown or forgotten, and the present one kept by a name.
fn saved_views(ui: &mut Ui, model: &Model, saved: &[&str], actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let menu = ui.menu_button(tr("ui-view-saved"), |ui| {
        for (i, name) in saved.iter().enumerate() {
            ui.horizontal(|ui| {
                if ui.button(*name).clicked() {
                    actions.push(Action::ShowView(i));
                    ui.close();
                }
                let forget = ui.small_button("\u{2715}");
                if named(forget, &format!("{} {name}", tr("ui-view-saved-forget"))).clicked() {
                    actions.push(Action::ForgetView(i));
                }
            });
        }
        let kept = ui.id().with("saved-view-name");
        let mut name: String = ui.data(|d| d.get_temp(kept)).unwrap_or_default();
        ui.horizontal(|ui| {
            let hint = tr("ui-view-saved-name");
            named(ui.add(egui::TextEdit::singleline(&mut name).desired_width(120.0).hint_text(&hint)), &hint);
            if ui.button(tr("ui-view-saved-keep")).clicked() {
                actions.push(Action::SaveView(std::mem::take(&mut name)));
                ui.close();
            }
        });
        ui.data_mut(|d| d.insert_temp(kept, name));
    });
    menu.response.on_hover_text(tr("ui-view-saved-hint"));
}

/// The switch of the run beside the machine's, and the list of what it can have otherwise: an effect, one value, a variant
/// of the project open, another file.
fn compare_with(ui: &mut Ui, model: &Model, view: &ViewInfo, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let (mut on, other) = view.compare;
    if ui.checkbox(&mut on, tr("ui-view-compare")).on_hover_text(tr("ui-view-compare-hint")).changed() {
        actions.push(Action::Compare(on, other.clone()));
    }
    if view.starting {
        ui.spinner();
    }
    // A wrapped row does not wrap a combo box (it is a row of its own inside): it goes on the next row here.
    if ui.available_size_before_wrap().x < 160.0 {
        ui.end_row();
    }
    let list = ComboBox::from_id_salt("view-compare").selected_text(other.name(model)).width(150.0);
    let list = list.close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside).show_ui(ui, |ui| {
        let kept = ui.id().with("compare-value");
        let mut text: String = ui.data(|d| d.get_temp(kept)).unwrap_or_default();
        ui.horizontal(|ui| {
            let hint = tr("ui-compare-value");
            named(ui.add(egui::TextEdit::singleline(&mut text).desired_width(200.0).hint_text(&hint)), &hint);
            if ui.add_enabled(!text.trim().is_empty(), egui::Button::new(tr("ui-compare-value-run"))).clicked() {
                actions.push(Action::Compare(true, Other::Value(text.trim().to_string())));
                ui.close();
            }
        });
        ui.data_mut(|d| d.insert_temp(kept, text));
        if ui.button(tr("ui-compare-file")).clicked() {
            actions.push(Action::CompareFile);
            ui.close();
        }
        let variants = model.views.project.iter().flat_map(|p| &p.project.variants);
        let variants =
            variants.filter(|v| v.entry.id == model.entry.id).map(|v| (true, Other::Variant(v.name.clone())));
        let effects = model.effects().into_iter().map(|(path, ..)| (on, Other::Effect(path)));
        for (run, choice) in variants.chain(effects) {
            if ui.selectable_label(choice == *other, choice.name(model)).clicked() {
                if choice != *other {
                    actions.push(Action::Compare(run, choice));
                }
                ui.close();
            }
        }
    });
    named(list.response, &tr("ui-view-compare"));
}

/// The view's own controls, over the 3D view: camera presets, what is drawn besides the parts, and how much
/// larger the deflections are drawn; the mode, the run compared, the tool's picture, and what the travelled path is
/// coloured by.
pub fn view_controls(
    ui: &mut Ui,
    model: &Model,
    overlays: Overlays,
    view: ViewInfo,
    simple: bool,
    actions: &mut Vec<Action>,
) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    Frame::new().fill(floating()).corner_radius(4).inner_margin(Margin::symmetric(8, 6)).show(ui, |ui| {
        ui.horizontal_wrapped(|ui| {
            for (key, yaw, pitch) in [
                ("ui-view-front", 0.0, 0.0),
                ("ui-view-side", 90.0, 0.0),
                ("ui-view-top", 0.0, 89.0),
                ("ui-view-iso", 30.0, 20.0),
            ] {
                if ui.button(tr(key)).clicked() {
                    actions.push(Action::View(yaw, pitch));
                }
            }
            if simple {
                return;
            }
            saved_views(ui, model, &view.saved, actions);
            // A button like the presets beside it, shown pressed while recording.
            if ui
                .add(egui::Button::new(tr("ui-view-record")).selected(view.recording))
                .on_hover_text(tr("ui-view-record-hint"))
                .clicked()
            {
                actions.push(Action::Record(!view.recording));
            }
            if ui.button(tr("ui-view-export")).on_hover_text(tr("ui-view-export-hint")).clicked() {
                actions.push(Action::Panels(PanelState { over: Some(Over::Export), ..view.panels }));
            }
            export::progress(ui, model, view.shooting, actions);
            if model.exaggeration != 1.0 {
                let factor = numbers::shown(&model.exaggeration.to_string());
                let label = model.tr.tr_arg("ui-view-real-scale", &factor);
                if ui
                    .button(RichText::new(label).color(ink(planned())))
                    .on_hover_text(tr("ui-view-exaggeration-hint"))
                    .clicked()
                {
                    actions.push(Action::Exaggeration(1.));
                }
            }
            let mut shown = overlays;
            let label = |quality: Quality| tr(&format!("ui-view-quality-{}", quality.id()));
            // A list does not go to the next row by itself as a button does: in a narrow view it ran over the panel beside.
            if ui.available_size_before_wrap().x < 150.0 {
                ui.end_row();
            }
            // As wide as its words: the list's own least width is that of a field.
            let list = ComboBox::from_id_salt("view-quality").width(0.0);
            let list = list
                .selected_text(format!("{}: {}", tr("ui-view-quality"), label(overlays.quality)))
                .show_ui(ui, |ui| {
                    for quality in Quality::ALL {
                        ui.selectable_value(&mut shown.quality, quality, label(quality));
                    }
                    ui.separator();
                    ui.checkbox(&mut shown.adaptive, tr("ui-view-adaptive")).on_hover_text(tr("ui-view-adaptive-hint"));
                })
                .response;
            named(list, &tr("ui-view-quality")).on_hover_text(tr("ui-view-quality-hint"));
            let (open, fold) = (shown.controls, if shown.controls { "ui-view-less" } else { "ui-view-more" });
            if ui.add(egui::Button::new(tr(fold)).selected(open)).on_hover_text(tr("ui-view-more-hint")).clicked() {
                shown.controls = !open;
            }
            if shown != overlays {
                actions.push(Action::Overlays(shown));
            }
        });
        // In a narrow view the colour scales come with the other controls: they would cover it.
        if overlays.controls || ui.available_width() > 600.0 {
            inspect::legends(ui, model, overlays, view.looked.scene);
        }
        if !simple {
            inspect::rows(ui, model, overlays, &view.looked, overlays.controls, actions);
        }
        if simple || !overlays.controls {
            return;
        }
        ui.horizontal_wrapped(|ui| {
            let mut shown = overlays;
            ui.checkbox(&mut shown.xray, tr("ui-view-xray")).on_hover_text(tr("ui-view-xray-hint"));
            ui.checkbox(&mut shown.forces, tr("ui-view-forces")).on_hover_text(tr("ui-view-forces-hint"));
            ui.checkbox(&mut shown.planned, tr("ui-view-planned")).on_hover_text(tr("ui-view-planned-hint"));
            ui.checkbox(&mut shown.load, tr("ui-view-load")).on_hover_text(tr("ui-view-load-hint"));
            ui.label(tr("ui-view-field")).on_hover_text(tr("ui-view-field-hint"));
            for field in Field::ALL {
                let id = field.id();
                // Before a cycle is analysed there are no settled temperatures.
                let there = field != Field::Settled || model.cycle_report.is_some() || shown.field == field;
                let one = egui::RadioButton::new(shown.field == field, tr(&format!("ui-view-field-{id}")));
                let one = ui.add_enabled(there, one);
                if one.clicked() {
                    shown.field = field;
                }
                let one = one.on_disabled_hover_text(tr("ui-legend-settled-none"));
                if field != Field::Off {
                    one.on_hover_text(tr(&format!("ui-view-field-{id}-hint")));
                }
            }
            if shown.field != overlays.field {
                shown.field_top = 0.0;
            }
            if shown != overlays {
                actions.push(Action::Overlays(shown));
            }
        });
        // What stands round the machine.
        ui.horizontal_wrapped(|ui| {
            let mut shown = overlays;
            ui.label(tr("ui-view-around"));
            for (on, name) in shown.around.flags().into_iter().zip(crate::hall::Surroundings::NAMES) {
                ui.checkbox(on, tr(&format!("ui-view-{name}"))).on_hover_text(tr(&format!("ui-view-{name}-hint")));
            }
            if shown.around.fence && !overlays.around.fence && crate::hall::distance(model).is_none() {
                actions.push(Action::RunView(sim_app::search_views::ViewJob::Safety));
            }
            if shown != overlays {
                actions.push(Action::Overlays(shown));
            }
            if overlays.around.fence {
                if let Some(m) = crate::hall::distance(model) {
                    let mm = numbers::shown(&format!("{:.0}", m * 1e3));
                    ui.colored_label(ink(measured()), model.tr.tr_arg("ui-view-fence-at", &mm));
                } else if model.views.running(sim_app::search_views::ViewJob::Safety) {
                    ui.spinner();
                } else if ui.button(tr("ui-view-fence-none")).on_hover_text(tr("ui-view-fence-none-hint")).clicked() {
                    // The config changed since, or the study found no distance: none is drawn.
                    actions.push(Action::RunView(sim_app::search_views::ViewJob::Safety));
                }
            }
        });
        // The aids for reading the view: which way the axes point, how large things are, how far each axis goes, and a
        // camera without perspective (the front, side and top presets above are then true elevations).
        ui.horizontal_wrapped(|ui| {
            let mut shown = overlays;
            ui.checkbox(&mut shown.triad, tr("ui-view-triad")).on_hover_text(tr("ui-view-triad-hint"));
            ui.checkbox(&mut shown.grid, tr("ui-view-grid")).on_hover_text(tr("ui-view-grid-hint"));
            ui.checkbox(&mut shown.travel, tr("ui-view-travel")).on_hover_text(tr("ui-view-travel-hint"));
            ui.checkbox(&mut shown.ortho, tr("ui-view-ortho")).on_hover_text(tr("ui-view-ortho-hint"));
            ui.checkbox(&mut shown.blur, tr("ui-view-blur")).on_hover_text(tr("ui-view-blur-hint"));
            let steady = ui.add_enabled(shown.can_steady(), Checkbox::new(&mut shown.steady, tr("ui-view-steady")));
            steady.on_hover_text(tr("ui-view-steady-hint")).on_disabled_hover_text(tr("ui-view-steady-ortho"));
            let against = crate::live::why_not(view.can_trace, &shown);
            let rays = ui.add_enabled(against.is_none(), Checkbox::new(&mut shown.rays, tr("ui-view-rays")));
            rays.on_hover_text(tr("ui-view-rays-hint"))
                .on_disabled_hover_text(tr(against.unwrap_or("ui-view-rays-hint")));
            ui.checkbox(&mut shown.turntable, tr("ui-view-turntable")).on_hover_text(tr("ui-view-turntable-hint"));
            ui.checkbox(&mut shown.frames, tr("ui-view-frames")).on_hover_text(tr("ui-view-frames-hint"));
            if shown != overlays {
                actions.push(Action::Overlays(shown));
            }
        });
        ui.horizontal_wrapped(|ui| {
            let mut shown = overlays;
            let mode = ui.add_enabled(view.has_mode, Checkbox::new(&mut shown.mode, tr("ui-view-mode")));
            mode.on_hover_text(tr("ui-view-mode-hint")).on_disabled_hover_text(tr("ui-view-mode-none"));
            if shown.mode {
                let mut hold = shown.mode_phase.is_some();
                if ui.checkbox(&mut hold, tr("ui-mode-hold")).changed() {
                    shown.mode_phase = hold.then_some(90.0);
                }
                if let Some(phase) = &mut shown.mode_phase {
                    ui.add(slide(phase, 0.0..=360.0).fixed_decimals(1).suffix("°"));
                }
            }
            ui.checkbox(&mut shown.tool_view, tr("ui-view-tool")).on_hover_text(tr("ui-view-tool-hint"));
            if shown.tool_view {
                for (i, key) in
                    ["ui-inset-oblique", "ui-inset-front", "ui-inset-right", "ui-inset-top"].iter().enumerate()
                {
                    ui.selectable_value(&mut shown.inset_view, i as u8, tr(key));
                }
            }
            if shown != overlays {
                actions.push(Action::Overlays(shown));
            }
            compare_with(ui, model, &view, actions);
        });
        ability_row(ui, model, overlays, view.time, actions);
        ui.horizontal_wrapped(|ui| {
            let mut shown = overlays;
            ui.label(tr("ui-view-trail"));
            for (color, key) in [
                (TrailColor::Plain, "ui-view-trail-plain"),
                (TrailColor::Speed, "ui-view-trail-speed"),
                (TrailColor::FollowingError, "ui-view-trail-error"),
            ] {
                ui.radio_value(&mut shown.trail, color, tr(key));
            }
            ui.checkbox(&mut shown.tube, tr("ui-view-tube")).on_hover_text(tr("ui-view-tube-hint"));
            if shown != overlays {
                actions.push(Action::Overlays(shown));
            }
        });
        // The scale the path is coloured by, between the lowest and highest value along it or from 0 to a top the
        // user fixes, so that two runs read alike; along the error, the tolerance in red.
        if let Some((low, high)) = view.range.filter(|_| overlays.trail != TrailColor::Plain) {
            let (factor, unit) =
                if overlays.trail == TrailColor::Speed { (1.0, tr("unit-m-per-s")) } else { (1e3, tr("unit-mm")) };
            let (low, high) = trail_scale(overlays, (low, high));
            scale_bar(
                ui,
                &numbers::shown(&format!("{:.3} {unit}", low * factor)),
                &numbers::shown(&format!("{:.3} {unit}", high * factor)),
                trail_color,
            );
            ui.horizontal_wrapped(|ui| {
                let mut shown = overlays;
                let mut fixed = shown.scale.is_some();
                if ui
                    .checkbox(&mut fixed, tr("ui-view-trail-fixed"))
                    .on_hover_text(tr("ui-view-trail-fixed-hint"))
                    .changed()
                {
                    shown.scale = fixed.then_some(high);
                }
                if let Some(top) = &mut shown.scale {
                    let mut value = *top * factor;
                    let field = ui.add(drag(&mut value).speed(0.01 * high * factor).suffix(format!(" {unit}")));
                    if named(field, &tr("ui-view-trail-fixed")).changed() {
                        *top = (value / factor).max(1e-9);
                    }
                }
                if overlays.trail == TrailColor::FollowingError {
                    let mut tolerance = shown.tolerance.is_some();
                    if ui
                        .checkbox(&mut tolerance, tr("ui-view-trail-tolerance"))
                        .on_hover_text(tr("ui-view-trail-tolerance-hint"))
                        .changed()
                    {
                        shown.tolerance = tolerance.then_some(high / 2.0);
                    }
                    if let Some(limit) = &mut shown.tolerance {
                        let mut value = *limit * 1e3;
                        let field = ui.add(drag(&mut value).speed(0.001).suffix(format!(" {}", tr("unit-mm"))));
                        if named(field, &tr("ui-view-trail-tolerance")).changed() {
                            *limit = (value / 1e3).max(0.0);
                        }
                        ui.colored_label(
                            ink(over_limit()),
                            format!("{} {}", sign(over_limit()), tr("ui-view-trail-over")),
                        );
                    }
                }
                if shown != overlays {
                    actions.push(Action::Overlays(shown));
                }
            });
        }
        let mut factor = model.exaggeration;
        ui.spacing_mut().slider_width = 120.0;
        let slider = slide(&mut factor, 1.0..=10_000.0).logarithmic(true).text(tr("ui-view-exaggeration"));
        if ui.add(slider).on_hover_text(tr("ui-view-exaggeration-hint")).changed() {
            actions.push(Action::Exaggeration(factor));
        }
    });
}

/// `control` with the name a screen reader says, where it shows a sign or nothing.
pub fn named(control: egui::Response, name: &str) -> egui::Response {
    control.ctx.accesskit_node_builder(control.id, |node| node.set_label(name));
    control
}

/// A wrapped row goes on to the next line before a list `width` wide and its name, where the line has no room for both:
/// a wrapped row does not wrap a list (a combo box), which ran past the panel's edge (the motor search's lists, at any
/// window size, since the panels no longer widen to what they hold). 120 pixels for the name and the list's arrow.
fn room_for_list(ui: &mut Ui, width: f32) {
    if ui.available_size_before_wrap().x < width + 120.0 {
        ui.end_row();
    }
}

/// A row of tabs: the one shown filled, the others plain.
fn tabs<T: Copy + PartialEq>(ui: &mut Ui, model: &Model, shown: T, all: &[(T, &str)]) -> Option<T> {
    let mut picked = None;
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.x = 2.0;
        for &(tab, key) in all {
            if ui.selectable_label(tab == shown, model.tr.tr(key)).clicked() && tab != shown {
                picked = Some(tab);
            }
        }
    });
    ui.separator();
    picked
}

/// What the user answers where edits would be lost: keep them in a file, drop them, or not do it after all.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Answer {
    Save,
    Discard,
    Cancel,
}

/// The question over everything else, while a switch of machine or the closing of the window waits for the answer.
/// `message` is the key of its wording for what is waiting.
pub fn unsaved(ctx: &egui::Context, model: &Model, message: &str, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let shown = egui::Modal::new("unsaved".into()).show(ctx, |ui| {
        ui.set_width(340.0);
        ui.heading(tr("ui-unsaved-title"));
        ui.label(tr(message));
        ui.add_space(6.0);
        ui.horizontal(|ui| {
            for (key, answer) in [
                ("ui-unsaved-save", Answer::Save),
                ("ui-unsaved-discard", Answer::Discard),
                ("ui-unsaved-cancel", Answer::Cancel),
            ] {
                if ui.button(tr(key)).clicked() {
                    actions.push(Action::Answer(answer));
                }
            }
        });
    });
    // Escape, or a click beside the question, is Cancel.
    if shown.should_close() {
        actions.push(Action::Answer(Answer::Cancel));
    }
}

/// Undo and redo of the config's edits, and a mark while the config differs from the file or default it came from.
fn history_row(ui: &mut Ui, model: &Model, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    ui.horizontal(|ui| {
        let undo = ui.add_enabled(model.can_undo(), egui::Button::new(tr("ui-undo")).small());
        if undo.on_hover_text(tr("ui-undo-hint")).clicked() {
            actions.push(Action::Undo);
        }
        let redo = ui.add_enabled(model.can_redo(), egui::Button::new(tr("ui-redo")).small());
        if redo.on_hover_text(tr("ui-redo-hint")).clicked() {
            actions.push(Action::Redo);
        }
        if model.dirty() {
            ui.label(RichText::new(tr("ui-modified")).small().color(ink(noted())))
                .on_hover_text(tr("ui-modified-hint"));
        }
    });
}

/// What the app has to say (a file that could not be read, a refused value, a job that ended), newest first, on every
/// tab: it is of what was done on whichever one. Many of them scroll, and the count says how many there are.
fn messages(ui: &mut Ui, model: &Model, actions: &mut Vec<Action>) {
    // In a scope of its own whether there are messages or not: the widgets below keep their ids when the first message
    // comes, so a drag on one of them goes on (with the strip drawn straight into `ui` it ended).
    ui.push_id("messages-strip", |ui| messages_strip(ui, model, actions));
}

/// The messages that end with a file or folder the app has written.
const WRITTEN: [&str; 15] = [
    "ui-fmu-written",
    "ui-exported",
    "ui-overlay-exported",
    "ui-project-written",
    "ui-plot-saved",
    "ui-video-saved",
    "ui-video-frames",
    "ui-video-failed",
    "ui-report-written",
    "ui-linear-written",
    "ui-config-saved",
    "cad-written",
    "schematic-axis-kept",
    "ui-crash-job",
    "ui-crash-left",
];

/// A message in words. A file's name in it stays as it is: a point in it is no decimal mark.
fn message_text(model: &Model, (key, detail): (&str, &str)) -> String {
    let text = model.tr.tr_arg(key, detail);
    if detail.contains('\\') || detail.starts_with('/') { text } else { numbers::shown(&text) }
}

fn messages_strip(ui: &mut Ui, model: &Model, actions: &mut Vec<Action>) {
    if model.messages.is_empty() {
        return;
    }
    let tr = |key: &str| model.tr.tr(key).to_string();
    ui.separator();
    ui.horizontal(|ui| {
        let title = match model.messages.len() {
            1 => tr("ui-messages"),
            n => model.tr.tr_arg("ui-messages-count", &n.to_string()),
        };
        ui.label(title);
        if ui.small_button(tr("ui-clear")).clicked() {
            actions.push(Action::ClearMessages);
        }
        copy_button(ui, model, "ui-copy-messages", || {
            model.messages.iter().map(|(key, detail)| vec![message_text(model, (key, detail))]).collect()
        });
    });
    ScrollArea::vertical().id_salt("messages").max_height(96.0).show(ui, |ui| {
        for (key, detail) in model.messages.iter().rev() {
            ui.horizontal_wrapped(|ui| {
                ui.colored_label(ink(noted()), message_text(model, (key, detail)));
                if WRITTEN.contains(key) && ui.small_button(tr("ui-folder-open")).on_hover_text(detail).clicked() {
                    actions.push(Action::Folder(crate::desk::FolderAction::Of(detail.clone())));
                }
            });
        }
    });
    ui.separator();
}

/// A config value as the list of changed values writes it.
fn value_text(value: &Value) -> String {
    match value {
        Value::Float(x) => short(*x),
        Value::String(text) => format!("{text:?}"),
        other => other.to_string(),
    }
}

/// The values the config has that its machine's default does not, each as it was and is, as the web page lists them:
/// what the machine was set up differently by, at a glance.
fn changed_params(ui: &mut Ui, model: &Model) {
    let changed = model.changed_params();
    if changed.is_empty() {
        return;
    }
    let title = model.tr.tr_arg("ui-param-changed", &changed.len().to_string());
    egui::CollapsingHeader::new(title).id_salt("changed-params").show(ui, |ui| {
        for (path, label, default, now) in changed {
            let was = default.as_ref().map_or_else(|| model.tr.tr("ui-param-no-default").to_string(), value_text);
            let row = format!("{label}: {was} → {}", value_text(&now));
            ui.add(Label::new(row).sense(Sense::hover())).on_hover_text(path);
        }
    });
    ui.separator();
}

/// The setup on the left: where the machine goes and how to drive it, which effects are modelled, the parameters,
/// and the config file with the parts it names.
pub fn setup(ui: &mut Ui, model: &Model, panels: PanelState, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let all = [
        (SetupTab::Motion, "ui-motion"),
        (SetupTab::Effects, "ui-effects"),
        (SetupTab::Parameters, "ui-parameters"),
        (SetupTab::Config, "ui-config"),
    ];
    history_row(ui, model, actions);
    messages(ui, model, actions);
    if let Some(tab) = tabs(ui, model, panels.setup, &all) {
        actions.push(Action::Panels(PanelState { setup: tab, ..panels }));
    }
    ScrollArea::vertical().show(ui, |ui| match panels.setup {
        SetupTab::Motion => {
            for (i, axis) in model.session.axes.iter().enumerate() {
                let mut value = model.target[i];
                ui.horizontal(|ui| {
                    let name = format!("{} [{}]", tr(axis.key), axis.unit);
                    let field = ui.add(drag(&mut value).speed(0.005).range(axis.min..=axis.max));
                    if named(field, &name).changed() {
                        actions.push(Action::Target(i, value));
                    }
                    ui.label(name);
                });
            }
            ui.horizontal_wrapped(|ui| {
                if ui.button(tr("ui-move")).clicked() {
                    actions.push(Action::Command(Command::MoveTo(model.target.clone())));
                }
                if ui.button(tr("ui-start-cycle")).clicked() {
                    actions.push(Action::Command(Command::StartCycle));
                }
                if ui.button(tr("ui-stop")).clicked() {
                    actions.push(Action::Command(Command::Stop));
                }
            });
            // Drives off: the holding brakes engage where the machine has them. Until enabled, nothing moves it.
            ui.horizontal_wrapped(|ui| {
                if ui.button(tr("ui-disable")).clicked() {
                    actions.push(Action::Command(Command::Disable));
                }
                if ui.button(tr("ui-enable")).clicked() {
                    actions.push(Action::Command(Command::Enable));
                }
            });
        }
        SetupTab::Effects => {
            for (path, key, mut on) in model.effects() {
                if ui.checkbox(&mut on, tr(&key)).on_hover_text(&path).changed() {
                    actions.push(Action::Param(path, Value::Boolean(on)));
                }
            }
        }
        SetupTab::Parameters => {
            // Any key of the config by its dotted path, as `sim-cli --set` takes it; Enter or the button applies it.
            let mut inputs = model.inputs.clone();
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("ui-set-value"));
                let field = ui.add(TextEdit::singleline(&mut inputs.assignment).desired_width(220.0));
                let entered = field.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
                if ui.button(tr("ui-set-value-apply")).clicked() || entered {
                    actions.push(Action::SetValue);
                }
            });
            // Only the parameters whose label or dotted path hold what is typed here are listed.
            ui.horizontal(|ui| {
                ui.label(tr("ui-param-filter"));
                let hint = tr("ui-param-filter-hint");
                ui.add(TextEdit::singleline(&mut inputs.param_filter).hint_text(hint).desired_width(f32::INFINITY));
            });
            if inputs != model.inputs {
                actions.push(Action::Inputs(inputs));
            }
            ui.separator();
            obstacles(ui, model, actions);
            faults(ui, model, actions);
            path_targets(ui, model, panels, actions);
            // In a scope of its own, empty or not: its first row comes with the first change of a drag, and drawn straight
            // into `ui` it changed the ids of the fields below, which ended the drag after one step.
            ui.push_id("changed-params", |ui| changed_params(ui, model));
            let filter = model.inputs.param_filter.as_str();
            for group in model.param_groups() {
                let shown: Vec<_> =
                    group.params.into_iter().filter(|(path, ..)| model.param_matches(path, filter)).collect();
                if shown.is_empty() {
                    continue;
                }
                // A group with a match is open for as long as the filter is there.
                let header =
                    egui::CollapsingHeader::new(tr(&group.key)).open((!filter.trim().is_empty()).then_some(true));
                header.show(ui, |ui| {
                    for (path, key, value) in shown {
                        ui.horizontal(|ui| {
                            // The config path on hover, as `--set` and the filter take it.
                            let hover = path.clone();
                            match value {
                                Value::Integer(mut n) => {
                                    if ui.add(drag(&mut n)).on_hover_text(&hover).changed() {
                                        actions.push(Action::Param(path, Value::Integer(n)));
                                    }
                                }
                                Value::Float(mut x) => {
                                    // One percent of the value per pixel dragged.
                                    let speed = if x == 0.0 { 1e-3 } else { x.abs() * 0.01 };
                                    let drag = drag(&mut x).speed(speed).min_decimals(2).max_decimals(8);
                                    if ui.add(drag).on_hover_text(&hover).changed() {
                                        actions.push(Action::Param(path, Value::Float(x)));
                                    }
                                }
                                _ => {}
                            }
                            ui.add(Label::new(tr(&key)).sense(Sense::hover())).on_hover_text(hover);
                        });
                    }
                });
            }
        }
        SetupTab::Config => {
            let mut inputs = model.inputs.clone();
            config(ui, model, &mut inputs, actions);
            if inputs != model.inputs {
                actions.push(Action::Inputs(inputs));
            }
        }
    });
}

/// The obstacles of the config: each one's name, centre and size in the 3D view's coordinates (the machine's bodies are
/// drawn there, which is not always the pose of its axes), and buttons to add one and to remove one. Every change goes
/// as one `Action::Obstacles`, so that it is one step to undo.
fn obstacles(ui: &mut Ui, model: &Model, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let list = model.obstacle_list();
    egui::CollapsingHeader::new(format!("{} ({})", tr("ui-obstacles"), list.len())).id_salt("obstacles").show(
        ui,
        |ui| {
            ui.label(RichText::new(tr("ui-obstacles-hint")).small().color(dim()));
            let mut edited = list.clone();
            let mut removed = None;
            for (i, obstacle) in edited.iter_mut().enumerate() {
                ui.push_id(i, |ui| {
                    ui.horizontal(|ui| {
                        ui.add(TextEdit::singleline(&mut obstacle.name).desired_width(140.0));
                        if ui.small_button(tr("ui-obstacle-remove")).clicked() {
                            removed = Some(i);
                        }
                    });
                    for (label, values, least) in [
                        ("ui-obstacle-centre", &mut obstacle.centre, -100.0),
                        ("ui-obstacle-size", &mut obstacle.size, sim_app::model::MIN_OBSTACLE_M),
                    ] {
                        ui.horizontal(|ui| {
                            for (axis, value) in ["x", "y", "z"].iter().zip(values.iter_mut()) {
                                let drag = drag(value).speed(0.005).range(least..=100.0).max_decimals(4);
                                ui.add(drag.prefix(format!("{axis} "))).on_hover_text(tr(label));
                            }
                            ui.label(RichText::new(tr(label)).small().color(dim()));
                        });
                    }
                    obstacle_motion(ui, &tr, &mut obstacle.rest);
                });
            }
            if let Some(i) = removed {
                actions.push(Action::RemoveObstacle(i));
            } else if edited != list {
                actions.push(Action::Obstacles(edited));
            }
            if ui.button(tr("ui-obstacle-add")).clicked() {
                actions.push(Action::AddObstacle);
            }
        },
    );
}

/// How an obstacle moves (`motion` of its entry, `rest`): it stands, goes from place to place at times, or rides on a
/// belt; and whether the cycle's moves wait for it.
fn obstacle_motion(ui: &mut Ui, tr: &dyn Fn(&str) -> String, rest: &mut toml::Table) {
    use toml::Value::{Array, Boolean, Float, Table};
    let number = |v: &toml::Value| v.as_float().or_else(|| v.as_integer().map(|i| i as f64)).unwrap_or(0.0);
    let three = |v: Option<&toml::Value>| -> [f64; 3] {
        let values: Vec<f64> = v.and_then(|v| v.as_array()).map(|a| a.iter().map(number).collect()).unwrap_or_default();
        values.try_into().unwrap_or_default()
    };
    let triple = |v: [f64; 3]| Array(v.iter().map(|x| Float(*x)).collect());
    let motion = rest.get("motion").and_then(|m| m.as_table()).cloned();
    let kind = match &motion {
        None => 0,
        Some(m) if m.contains_key("at_s") => 1,
        Some(_) => 2,
    };
    ui.horizontal(|ui| {
        for (k, key) in ["ui-obstacle-stands", "ui-obstacle-goes", "ui-obstacle-belt"].into_iter().enumerate() {
            if !ui.selectable_label(kind == k, tr(key)).clicked() || kind == k {
                continue;
            }
            let table =
                |list: [(&str, toml::Value); 3]| Table(list.map(|(k, v)| (k.to_string(), v)).into_iter().collect());
            match k {
                0 => {
                    rest.remove("motion");
                    rest.remove("wait");
                }
                1 => {
                    let shift = Array(vec![triple([0.0; 3]), triple([0.0, 0.5, 0.0])]);
                    let at = Array(vec![Float(0.0), Float(1.0)]);
                    rest.insert("motion".into(), table([("at_s", at), ("shift_m", shift), ("repeat", Boolean(false))]));
                }
                _ => {
                    let (speed, length, pitch) = (triple([0.0, 0.2, 0.0]), Float(1.0), Float(0.4));
                    let belt = [("velocity_m_s", speed), ("length_m", length), ("pitch_m", pitch)];
                    rest.insert("motion".into(), table(belt));
                }
            }
        }
    });
    let Some(mut motion) = motion.filter(|_| rest.contains_key("motion")) else { return };
    let was = motion.clone();
    let drag = |ui: &mut Ui, value: &mut f64, range: std::ops::RangeInclusive<f64>, prefix: &str| {
        ui.add(drag(value).speed(0.005).range(range).max_decimals(4).prefix(prefix));
    };
    let place = |ui: &mut Ui, values: &mut [f64; 3]| {
        for (axis, value) in ["x ", "y ", "z "].into_iter().zip(values.iter_mut()) {
            drag(ui, value, -100.0..=100.0, axis);
        }
    };
    if kind == 1 {
        let list = |key: &str| motion.get(key).and_then(|v| v.as_array()).cloned().unwrap_or_default();
        let mut rows: Vec<(f64, [f64; 3])> =
            list("at_s").iter().map(number).zip(list("shift_m").iter().map(|s| three(Some(s)))).collect();
        let mut repeat = motion.get("repeat").and_then(|r| r.as_bool()).unwrap_or(false);
        let mut gone = None;
        let many = rows.len() > 2;
        for (k, (t, shift)) in rows.iter_mut().enumerate() {
            ui.horizontal(|ui| {
                drag(ui, t, 0.0..=1e4, "s ");
                place(ui, shift);
                if many
                    && named(ui.small_button("×"), &tr("ui-obstacle-remove"))
                        .on_hover_text(tr("ui-obstacle-remove"))
                        .clicked()
                {
                    gone = Some(k);
                }
            });
        }
        if let Some(k) = gone {
            rows.remove(k);
        }
        ui.horizontal(|ui| {
            if ui.small_button(tr("ui-obstacle-place")).clicked()
                && let [.., (t0, _), (t1, last)] = rows[..]
            {
                rows.push((2.0 * t1 - t0, last));
            }
            ui.checkbox(&mut repeat, tr("ui-obstacle-repeat"));
        });
        // Over and over it begins where it ends: at the first place again.
        if repeat
            && let (Some((t0, first)), Some((t1, last))) = (rows.first().copied(), rows.last().copied())
            && first != last
        {
            rows.push((2.0 * t1 - t0, first));
        }
        motion.insert("at_s".into(), Array(rows.iter().map(|r| Float(r.0)).collect()));
        motion.insert("shift_m".into(), Array(rows.iter().map(|r| triple(r.1)).collect()));
        motion.insert("repeat".into(), Boolean(repeat));
    } else {
        let mut velocity = three(motion.get("velocity_m_s"));
        ui.horizontal(|ui| {
            place(ui, &mut velocity);
            ui.label(RichText::new(tr("ui-obstacle-speed")).small().color(dim()));
        });
        motion.insert("velocity_m_s".into(), triple(velocity));
        ui.horizontal(|ui| {
            for (key, label) in [("length_m", "ui-obstacle-length"), ("pitch_m", "ui-obstacle-pitch")] {
                let mut value = motion.get(key).map_or(0.0, number);
                drag(ui, &mut value, 0.01..=100.0, "");
                ui.label(RichText::new(tr(label)).small().color(dim()));
                motion.insert(key.into(), Float(value));
            }
        });
    }
    if motion != was && rest.get("motion").and_then(|m| m.as_table()) == Some(&was) {
        rest.insert("motion".into(), Table(motion));
    }
    let mut wait = rest.get("wait").and_then(|w| w.as_bool()).unwrap_or(false);
    if ui.checkbox(&mut wait, tr("ui-obstacle-wait")).on_hover_text(tr("ui-obstacle-wait-hint")).changed() {
        if wait {
            rest.insert("wait".into(), Boolean(true))
        } else {
            rest.remove("wait")
        };
    }
}

/// The faults of the config (`[[fault]]`): each one's part, kind, severity, start and ramp, Remove, and a choice of part and kind to
/// add (what the machine takes, `Model::fault_choices`). The edits of a number go as one `Action::Faults`, a new or removed
/// one as its own, so that each is one step to undo; the config refuses what the machine cannot take and says why.
fn faults(ui: &mut Ui, model: &Model, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let list = model.fault_list();
    egui::CollapsingHeader::new(format!("{} ({})", tr("ui-faults"), list.len())).id_salt("faults").show(ui, |ui| {
        ui.label(RichText::new(tr("ui-faults-hint")).small().color(dim()));
        let mut edited = list.clone();
        let mut removed = None;
        for (i, fault) in edited.iter_mut().enumerate() {
            ui.push_id(i, |ui| {
                ui.horizontal(|ui| {
                    ui.label(format!("{} / {}", fault.part, fault.kind));
                    // Else it looks like a configured fault of the same part and kind, but replaces rather than layers.
                    if fault.rest.get("injected").and_then(|v| v.as_bool()) == Some(true) {
                        let mark = RichText::new(tr("ui-fault-injected")).small().color(dim());
                        ui.label(mark).on_hover_text(tr("ui-fault-injected-hint"));
                    }
                    if ui.small_button(tr("ui-fault-remove")).clicked() {
                        removed = Some(i);
                    }
                });
                ui.horizontal(|ui| {
                    let severity = drag(&mut fault.severity).speed(0.01).range(0.0..=1.0).max_decimals(3);
                    ui.add(severity.prefix(format!("{} ", tr("ui-fault-severity"))));
                    let start = drag(&mut fault.start_s).speed(0.01).range(0.0..=1e6).max_decimals(3);
                    ui.add(start.prefix(format!("{} ", tr("ui-fault-start")))).on_hover_text(tr("ui-fault-start-hint"));
                    let ramp = drag(&mut fault.ramp_s).speed(0.01).range(0.0..=1e6).max_decimals(3);
                    ui.add(ramp.prefix(format!("{} ", tr("ui-fault-ramp")))).on_hover_text(tr("ui-fault-ramp-hint"));
                });
            });
        }
        if let Some(i) = removed {
            actions.push(Action::RemoveFault(i));
        } else if edited != list {
            actions.push(Action::Faults(edited));
        }
        if model.job_progress(JobRef::Diagnosis).is_some() {
            ui.horizontal(|ui| job_bar(ui, model, JobRef::Diagnosis, 50.0, actions));
        } else if !list.is_empty()
            && ui.button(tr("ui-fault-diagnose")).on_hover_text(tr("ui-fault-diagnose-hint")).clicked()
        {
            actions.push(Action::DiagnoseFaults);
        }
        if let Some((config, found)) = &model.insight.diagnosis {
            if *config != model.config {
                ui.label(RichText::new(tr("ui-fault-diagnosis-old")).small().color(dim()));
            }
            for line in found.lines(&model.tr) {
                ui.label(RichText::new(numbers::shown(&line)).small());
            }
        }
        let choices = model.fault_choices();
        if choices.is_empty() {
            return;
        }
        let id = ui.id().with("fault-choice");
        let (mut part, mut kind): (usize, usize) = ui.data(|d| d.get_temp(id)).unwrap_or((0, 0));
        part = part.min(choices.len() - 1);
        kind = kind.min(choices[part].1.len().saturating_sub(1));
        ui.horizontal(|ui| {
            egui::ComboBox::from_id_salt("fault-part").selected_text(choices[part].0.as_str()).show_ui(ui, |ui| {
                for (k, (name, _)) in choices.iter().enumerate() {
                    if ui.selectable_value(&mut part, k, name.as_str()).changed() {
                        kind = 0;
                    }
                }
            });
            let shown = choices[part].1.get(kind).copied().unwrap_or_default();
            egui::ComboBox::from_id_salt("fault-kind").selected_text(shown).show_ui(ui, |ui| {
                for (k, name) in choices[part].1.iter().enumerate() {
                    ui.selectable_value(&mut kind, k, *name);
                }
            });
            if ui.button(tr("ui-fault-add")).clicked()
                && let Some(name) = choices[part].1.get(kind)
            {
                actions.push(Action::AddFault(choices[part].0.clone(), name.to_string()));
            }
        });
        ui.data_mut(|d| d.insert_temp(id, (part, kind)));
    });
}

/// The cycle's targets, in order, each with Remove, and the switch that has a click in the 3D view add one: the tool's
/// pose that puts it on the line the click looked along. The optimiser then finds the way round the obstacles between
/// them (`route`).
fn path_targets(ui: &mut Ui, model: &Model, panels: PanelState, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let targets = model.waypoints();
    if targets.is_empty() {
        return;
    }
    egui::CollapsingHeader::new(format!("{} ({})", tr("ui-path-targets"), targets.len())).id_salt("path-targets").show(
        ui,
        |ui| {
            ui.label(RichText::new(tr("ui-path-hint")).small().color(dim()));
            let mut place = panels.place;
            let can = model.can_place();
            let switch = ui.add_enabled(can, Checkbox::new(&mut place, tr("ui-path-place")));
            switch.on_disabled_hover_text(tr("ui-path-no-mapping"));
            if place != panels.place {
                actions.push(Action::Panels(PanelState { place, place_after: None, ..panels }));
            }
            if let Some(i) = panels.place_after.filter(|_| panels.place) {
                ui.label(RichText::new(model.tr.tr_arg("ui-path-after", &(i + 1).to_string())).small().color(dim()));
            }
            ui.horizontal_wrapped(|ui| {
                let find = ui.add_enabled(!model.route_running(), egui::Button::new(tr("ui-route-find")));
                if find.on_hover_text(tr("ui-route-find-hint")).clicked() {
                    actions.push(Action::FindRoute);
                }
                if model.route.is_some() {
                    if ui.button(tr("ui-route-apply")).clicked() {
                        actions.push(Action::ApplyRoute);
                    }
                    if ui.button(tr("ui-route-discard")).clicked() {
                        actions.push(Action::DiscardRoute);
                    }
                }
            });
            for (i, target) in targets.iter().enumerate() {
                ui.horizontal(|ui| {
                    let values: Vec<String> = target.iter().map(|v| numbers::shown(&format!("{v:.3}"))).collect();
                    ui.label(format!("{} {}", i + 1, values.join("  ")));
                    if ui.small_button(tr("ui-path-after-here")).clicked() {
                        actions.push(Action::Panels(PanelState { place: true, place_after: Some(i), ..panels }));
                    }
                    if ui.small_button(tr("ui-path-remove")).clicked() {
                        actions.push(Action::RemoveWaypoint(i));
                    }
                });
            }
        },
    );
}

/// The check picked in the top bar: per motor its value, limit and how much of the limit it uses.
fn picked_check(ui: &mut Ui, model: &Model, check: &'static str, panels: PanelState, actions: &mut Vec<Action>) {
    let Some((_, verdicts, _)) = &model.cycle_report else { return };
    let tr = |key: &str| model.tr.tr(key).to_string();
    Frame::new().fill(inset()).corner_radius(4).inner_margin(Margin::same(10)).show(ui, |ui| {
        ui.set_width(ui.available_width());
        ui.horizontal(|ui| {
            ui.heading(tr(&model.check_key(check, None)));
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if ui.small_button(tr("ui-close")).clicked() {
                    actions.push(Action::Panels(PanelState { check: None, ..panels }));
                }
            });
        });
        Grid::new("picked-check").num_columns(4).spacing(vec2(14.0, 6.0)).show(ui, |ui| {
            for key in ["ui-verdict-motor", "ui-verdict-value", "ui-verdict-limit", "ui-verdict-used"] {
                ui.label(RichText::new(tr(key)).small().color(dim()));
            }
            ui.end_row();
            for v in verdicts.iter().filter(|v| v.check == check) {
                ui.label(v.motor.map_or(String::new(), |k| tr(model.session.motors[k].key)));
                verdict_cells(ui, model, v);
            }
        });
        copy_button(ui, model, "ui-copy-table", || {
            let head = ["ui-verdict-motor", "ui-verdict-value", "ui-verdict-limit", "ui-verdict-used"].map(tr).to_vec();
            let row = |v: &Verdict| {
                let motor = v.motor.map_or(String::new(), |k| tr(model.session.motors[k].key));
                let (value, limit) = verdict_texts(v);
                vec![motor, value, limit, usage(v).map_or(String::new(), |used| share_text(model, used, v.ok))]
            };
            std::iter::once(head).chain(verdicts.iter().filter(|v| v.check == check).map(row)).collect()
        });
        let judged_otherwise = verdicts.iter().any(|v| v.check == check && v.limit != 0.0 && usage(v).is_none());
        let direction = if judged_otherwise {
            "ui-verdict-judged-otherwise"
        } else if check == "belt-least-tension" {
            "ui-verdict-above"
        } else if AT_LEAST.contains(&check) {
            "ui-verdict-at-least"
        } else {
            "ui-verdict-at-most"
        };
        ui.label(RichText::new(tr(direction)).small().color(dim()));
        formulas(ui, model, verdicts, check);
    });
    ui.add_space(6.0);
}

/// The picked check's formulas with the numbers of the analysed cycle, folded away until asked for.
fn formulas(ui: &mut Ui, model: &Model, verdicts: &[Verdict], check: &str) {
    let Some(marks) = &model.cycle_marks else { return };
    let tr = |key: &str| model.tr.tr(key).to_string();
    egui::CollapsingHeader::new(tr("ui-verdict-formula")).id_salt("check-formula").show(ui, |ui| {
        for (v, e) in verdicts.iter().zip(&marks.explained).filter(|(v, _)| v.check == check) {
            let Some((e, unit)) = e else { continue };
            if let Some(k) = v.motor {
                ui.label(RichText::new(tr(model.session.motors[k].key)).strong());
            }
            for line in e.lines(v, unit, &model.tr) {
                ui.label(RichText::new(numbers::shown(&line)).small());
            }
        }
        if let Some(e) =
            verdicts.iter().zip(&marks.explained).find(|(v, _)| v.check == check).and_then(|(_, e)| e.as_ref())
        {
            ui.label(RichText::new(format!("docs/model-reference.md#{}", e.0.section)).small().color(dim()));
        }
    });
}

/// A verdict's value and limit as text.
fn verdict_texts(v: &Verdict) -> (String, String) {
    let (value, limit) = sim_app::model::short_pair(v.value, v.limit, v.ok);
    if sim_components::marks::life_above_cap(v) {
        return (format!("> {:e}", sim_components::marks::LIFE_CAP_H), limit);
    }
    (value, limit)
}

/// A verdict's value, limit and share of the limit as cells of a grid row, and the row's end.
fn verdict_cells(ui: &mut Ui, model: &Model, v: &Verdict) {
    let (value, limit) = verdict_texts(v);
    ui.label(numbers::shown(&value));
    ui.label(numbers::shown(&limit));
    match usage(v) {
        Some(used) => drop(ui.horizontal(|ui| {
            gauge_bar(ui, 90.0, used, v.ok);
            ui.label(RichText::new(marked_share(model, used, v.ok)).color(ink(margin_color(used, v.ok))));
        })),
        None => {
            let (key, color) = if v.ok { ("ui-verdict-passes", passing()) } else { ("ui-verdict-fails", over_limit()) };
            ui.label(RichText::new(format!("{} {}", sign(color), model.tr.tr(key))).color(ink(color)));
        }
    }
    ui.end_row();
}

/// "Motor A  1250 1/min"
pub fn label_text(model: &Model, label: &sim_core::Label) -> String {
    // Rounded first and `+ 0.0`, so that a motor at rest reads 0 rpm and not -0.
    let scale = 10f64.powi(label.decimals as i32);
    let value = (label.value * scale).round() / scale + 0.0;
    numbers::shown(&format!(
        "{}  {:.*} {}",
        model.tr.tr(label.owner_key),
        label.decimals,
        value,
        model.tr.tr(label.unit_key)
    ))
}

/// The part clicked in the 3D view, in the `scene` it is drawn from: its name, the live values written next to it,
/// and the checks of the analysed cycle that concern it (`concerns`).
fn inspector(
    ui: &mut Ui,
    model: &Model,
    (scene, library): (&Scene, Option<&crate::maker_cad::Library>),
    (id, nth): (&'static str, usize),
    panels: PanelState,
    actions: &mut Vec<Action>,
) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    Frame::new().fill(inset()).corner_radius(4).inner_margin(Margin::same(10)).show(ui, |ui| {
        ui.set_width(ui.available_width());
        ui.horizontal(|ui| {
            ui.heading(tr(&format!("part-{id}")));
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if ui.small_button(tr("ui-close")).clicked() {
                    actions.push(Action::Panels(PanelState { part: None, ..panels }));
                }
                for (key, action) in [("ui-parts-alone", Action::IsolatePicked), ("ui-parts-hide", Action::HidePicked)]
                {
                    if ui.small_button(tr(key)).on_hover_text(tr("ui-parts-hint")).clicked() {
                        actions.push(action);
                    }
                }
            });
        });
        let body = model.body_of((id, nth)).filter(|_| model.drawing.is_none());
        if let Some(body) = body
            && ui.button(tr("schematic-build")).on_hover_text(tr("schematic-build-tip")).clicked()
        {
            use sim_app::model::Draw;
            actions.extend([Draw::Open(false), Draw::Select(Some(body))].map(Action::Draw));
        }
        inspect::cad_file(ui, model, scene, library, (id, nth), actions);
        // The labels drawn near the part are its live values.
        // shortcut: near is within 0.2 m of the part's middle, which fits drive units of a few hundred millimetres; upgrade to
        // labels naming their part when a machine puts them further away.
        if let Some(part) = scene.parts.iter().filter(|p| p.id == id).nth(nth) {
            let near = |l: &&sim_core::Label| {
                l.pos.iter().zip(part.pos).map(|(a, b)| (a - b).powi(2)).sum::<f64>() < 0.2f64.powi(2)
            };
            for label in scene.labels.iter().filter(near) {
                ui.label(RichText::new(label_text(model, label)).color(ink(measured())));
            }
        }
        let Some((_, verdicts, _)) = &model.cycle_report else {
            ui.label(RichText::new(tr("ui-verdicts-none")).small().color(dim()));
            return;
        };
        let mine: Vec<_> = verdicts.iter().filter(|v| concerns(v, id, nth)).collect();
        if mine.is_empty() {
            ui.label(RichText::new(tr("ui-inspect-no-checks")).small().color(dim()));
            return;
        }
        // Long check names wrap, so that the panel keeps its width.
        Grid::new("inspector").num_columns(4).max_col_width(170.0).spacing(vec2(14.0, 6.0)).show(ui, |ui| {
            for key in ["ui-inspect-check", "ui-verdict-value", "ui-verdict-limit", "ui-verdict-used"] {
                ui.label(RichText::new(tr(key)).small().color(dim()));
            }
            ui.end_row();
            for v in mine {
                ui.label(tr(&model.check_key(v.check, v.motor)));
                verdict_cells(ui, model, v);
            }
        });
    });
    ui.add_space(6.0);
}

/// The timeline over the bottom of the 3D view, `width` wide: back to live, a step back, replay, a step on, the
/// recorded `span` of simulated time to scrub through, and the replay speed.
pub fn timeline(
    ui: &mut Ui,
    model: &Model,
    timeline: Timeline,
    span: (f64, f64),
    width: f32,
    actions: &mut Vec<Action>,
) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    Frame::new().fill(floating()).corner_radius(4).inner_margin(Margin::symmetric(8, 5)).show(ui, |ui| {
        ui.set_width(width);
        // Wrapped: in a narrow view the time and the speed buttons go to a second row rather than out of the view.
        ui.horizontal_wrapped(|ui| {
            let live = timeline.time.is_none();
            if ui.selectable_label(live, tr("ui-timeline-live")).on_hover_text(tr("ui-timeline-live-hint")).clicked()
                && !live
            {
                actions.push(Action::Timeline(Timeline { time: None, playing: false, ..timeline }));
            }
            if named(ui.button("|◀"), &tr("ui-timeline-back")).on_hover_text(tr("ui-timeline-step-hint")).clicked() {
                actions.push(Action::Step(false));
            }
            if named(ui.button(if timeline.playing { "\u{23f8}" } else { "▶" }), &tr("ui-timeline-play"))
                .on_hover_text(tr("ui-timeline-play-hint"))
                .clicked()
            {
                actions.push(Action::Timeline(timeline.toggled(span)));
            }
            if named(ui.button("▶|"), &tr("ui-timeline-on")).on_hover_text(tr("ui-timeline-step-hint")).clicked() {
                actions.push(Action::Step(true));
            }
            let mut time = timeline.time.unwrap_or(span.1);
            // The slider takes what the time and the speed buttons after it leave: a fixed 250 pixels for them let the
            // last button stick out of the view once the time had two digits.
            let shown = |time: f64| numbers::shown(&format!("{time:.3} {}  {:+.3} {}", "s", time - span.1, "s"));
            let font = egui::TextStyle::Body.resolve(ui.style());
            let width = |text: String| ui.painter().layout_no_wrap(text, font.clone(), chalk()).size().x;
            let (gap, padding) = (ui.spacing().item_spacing.x, 2.0 * ui.spacing().button_padding.x);
            let after = gap
                + width(shown(time))
                + [0.1, 0.25, 1.0].map(|s| gap + padding + width(format!("{s}×"))).iter().sum::<f32>();
            // What is left of this row (a wrapped row's `available_width` is that of a whole row).
            ui.spacing_mut().slider_width = (ui.available_size_before_wrap().x - after - 2.0).max(60.0);
            let slider = named(ui.add(slide(&mut time, span.0..=span.1).show_value(false)), &tr("ui-timeline"));
            if slider.changed() {
                actions.push(Action::Timeline(Timeline { time: Some(time), playing: false, ..timeline }));
            }
            // The first contact with an obstacle as a red mark on the slider, where it lies in the recorded span.
            if let Some(contact) = model.scene.first_contact.filter(|t| *t >= span.0 && *t <= span.1 && span.1 > span.0)
            {
                let rect = slider.rect;
                let x = rect.left() + (rect.width() * ((contact - span.0) / (span.1 - span.0)) as f32);
                let mark = egui::Rect::from_center_size(egui::pos2(x, rect.center().y), egui::vec2(3.0, rect.height()));
                ui.painter().rect_filled(mark, 1.0, over_limit());
                ui.interact(mark.expand(2.0), ui.id().with("contact-mark"), egui::Sense::hover()).on_hover_text(
                    model.tr.tr_arg("ui-timeline-contact-hint", &numbers::shown(&format!("{contact:.3}"))),
                );
            }
            // The time shown, and how far back from the newest scene: the scopes' right edge.
            let text = RichText::new(shown(time)).color(if live { chalk() } else { ink(measured()) });
            ui.add(Label::new(text).wrap_mode(TextWrapMode::Extend));
            for speed in [0.1, 0.25, 1.0] {
                if ui
                    .selectable_label(timeline.speed == speed, format!("{speed}×"))
                    .on_hover_text(tr("ui-timeline-speed-hint"))
                    .clicked()
                {
                    actions.push(Action::Timeline(Timeline { speed, ..timeline }));
                }
            }
        });
    });
}

/// The tools on the right, one tab per computation, each with its run button and its results. A result arrives in
/// the tab its run was started from, so the tabs stay where the user put them.
/// The part clicked in the 3D view is inspected at the top of every tab, in the `scene` the view draws.
pub fn tools(
    ui: &mut Ui,
    model: &Model,
    (scene, library): (&Scene, Option<&crate::maker_cad::Library>),
    panels: PanelState,
    actions: &mut Vec<Action>,
    scroll: Option<f32>,
    ghost: bool,
    tolerance: Option<f64>,
) {
    let all = [
        (ToolTab::Cycle, "ui-analysis"),
        (ToolTab::EffectViews, "ui-effect-views"),
        (ToolTab::Search, "ui-search"),
        (ToolTab::Design, "ui-design"),
        (ToolTab::Project, "ui-project-tab"),
        (ToolTab::Practice, "ui-practice"),
        (ToolTab::Cad, "ui-cad-tab"),
        (ToolTab::Path, "ui-path"),
        (ToolTab::Trace, "ui-trace"),
        (ToolTab::Sweep, "ui-sweep-tab"),
        (ToolTab::Tuning, "ui-tuning"),
        (ToolTab::Runs, "ui-runs"),
        (ToolTab::Views, "ui-views"),
        (ToolTab::Loop, "ui-loop-tab"),
    ];
    if let Some(tab) = tabs(ui, model, panels.tools, &all) {
        actions.push(Action::Panels(PanelState { tools: tab, ..panels }));
    }
    // `scroll`: the screenshot hook's way to get a part further down into the picture.
    let area = ScrollArea::vertical().id_salt(("tools", panels.tools as u8));
    let area = if let Some(offset) = scroll { area.vertical_scroll_offset(offset) } else { area };
    area.show(ui, |ui| {
        let mut inputs = model.inputs.clone();
        if let Some(part) = panels.part {
            inspector(ui, model, (scene, library), part, panels, actions);
        }
        match panels.tools {
            ToolTab::Cycle => {
                if let Some(check) = panels.check {
                    picked_check(ui, model, check, panels, actions);
                }
                analysis(ui, model, &mut inputs, actions);
            }
            ToolTab::EffectViews => effects(ui, model, &mut inputs, actions),
            ToolTab::Search => search_views::search(ui, model, &mut inputs, actions),
            ToolTab::Design => design::tab(ui, model, &mut inputs, actions),
            ToolTab::Project => project::tab(ui, model, &mut inputs, actions),
            ToolTab::Practice => practice::tab(ui, model, &mut inputs, actions),
            ToolTab::Cad => cad::tab(ui, model, &mut inputs, actions),
            ToolTab::Path => path(ui, model, &mut inputs, actions),
            ToolTab::Trace => trace(ui, model, &mut inputs, actions),
            ToolTab::Sweep => sweep(ui, model, &mut inputs, actions),
            ToolTab::Tuning => {
                crate::views::mode_list(ui, model, actions);
                tuning(ui, model, actions)
            }
            ToolTab::Runs => runs(ui, model, &mut inputs, ghost, actions),
            ToolTab::Views => crate::views::views(ui, model, tolerance, actions),
            ToolTab::Loop => crate::loop_view::loop_response(ui, model, actions),
        }
        if inputs != model.inputs {
            actions.push(Action::Inputs(inputs));
        }
    });
}

/// `model::short` as the window writes it: with the language's decimal mark.
pub fn short(value: f64) -> String {
    numbers::shown(&sim_app::model::short(value))
}

/// A field for a number, typed with a comma or a point (`numbers::parse`) or dragged.
pub fn drag<N: egui::emath::Numeric>(value: &mut N) -> DragValue<'_> {
    // Taken when the field is left: what is refused then would leave the number typed up to there.
    DragValue::new(value).custom_parser(numbers::parse).update_while_editing(false)
}

/// A slider whose number is typed as in `drag`.
pub fn slide<N: egui::emath::Numeric>(value: &mut N, range: std::ops::RangeInclusive<N>) -> Slider<'_> {
    Slider::new(value, range).custom_parser(numbers::parse).update_while_editing(false)
}

fn number(value: f64) -> String {
    numbers::shown(&format!("{value:.4}"))
}

/// The colour of a signal's owner, the same in every plot (`runs::owner_slot`): motor 2 has one colour in the
/// scopes, the torque-speed plot, the sweep and the run comparison.
fn owner_color(model: &Model, owner_key: &str) -> Color32 {
    let session = &model.session;
    colours()[owner_slot(owner_key, &session.signals, &session.axes, &session.motors) % colours().len()]
}

/// The fewest pixels between two grid lines (egui_plot's default), from which `ticks` tells a value's size on screen.
const GRID_PIXELS: f32 = 8.0;
/// The fewest pixels between two labelled ticks: a line of the plots' text and a little room.
const TICK_PIXELS: f32 = 20.0;

/// Labelled ticks on a value axis at 1, 2 or 5 times a power of ten, the smallest such step at least `TICK_PIXELS`
/// apart, between two and five on a scope: egui_plot's own steps of powers of ten, labelled only from 20 pixels
/// apart, left a plot 150 pixels high (some 100 of them for the values) often with 0 alone.
fn ticks(input: GridInput) -> Vec<GridMark> {
    ticks_apart(input, TICK_PIXELS)
}

/// Labelled ticks on the time or speed axis, as `ticks` with room for a number across: egui_plot's own steps of powers of
/// ten, labelled only from 60 pixels apart, left a planned path 0.7 m across 340 pixels with 0 alone.
pub fn x_ticks(input: GridInput) -> Vec<GridMark> {
    ticks_apart(input, X_TICK_PIXELS)
}

/// The fewest pixels between two labelled ticks across: a number and a gap.
const X_TICK_PIXELS: f32 = 60.0;

fn ticks_apart(input: GridInput, pixels: f32) -> Vec<GridMark> {
    let (low, high) = input.bounds;
    // At most some twenty: a plot not laid out yet has no size to go by.
    let raw = (pixels as f64 / GRID_PIXELS as f64 * input.base_step_size).max((high - low) / 20.0);
    if !(raw.is_finite() && raw > 0.0) {
        return Vec::new();
    }
    let power = 10f64.powf(raw.log10().floor());
    let step = [1.0, 2.0, 5.0, 10.0].into_iter().map(|f| f * power).find(|s| *s >= raw).unwrap_or(10.0 * power);
    let (first, last) = ((low / step).ceil() as i64, (high / step).floor() as i64);
    (first..=last).map(|i| GridMark { value: i as f64 * step, step_size: step }).collect()
}

/// A tick's value with the decimals its step needs: 0.5 with one. egui_plot rounds the step's logarithm, which
/// printed the tick at 0.5 as "0".
fn tick_label(mark: GridMark, _: &std::ops::RangeInclusive<f64>) -> String {
    let decimals = (-mark.step_size.log10().floor()).max(0.0) as usize;
    numbers::shown(&format!("{:.*}", decimals, if mark.value.abs() < mark.step_size * 1e-6 { 0.0 } else { mark.value }))
}

/// A plot as every panel draws it: with the ticks of `ticks`.
pub fn plot<'a>(id: impl std::hash::Hash + std::fmt::Debug) -> Plot<'a> {
    // Labels at full strength from `TICK_PIXELS` apart; egui_plot fades them in from 20 to 30.
    let axis = AxisHints::new_y().label_spacing(TICK_PIXELS - 4.0..=TICK_PIXELS).formatter(tick_label);
    let across = AxisHints::new_x().label_spacing(X_TICK_PIXELS - 20.0..=X_TICK_PIXELS - 10.0).formatter(tick_label);
    Plot::new(id)
        .grid_spacing(GRID_PIXELS..=300.0)
        .y_grid_spacer(ticks)
        .custom_y_axes(vec![axis])
        .x_grid_spacer(x_ticks)
        .custom_x_axes(vec![across])
}

/// A right click on a plot offers to copy its values, all or those where the click was, and to save it: as SVG, drawn as the sizing report draws its plots, or as PNG, a picture
/// of the plot as the window shows it. `series` (name, points, drawn as dots) is only worked out when one is picked.
pub fn save_menu<R>(
    drawn: &egui_plot::PlotResponse<R>,
    model: &Model,
    title: &str,
    x_label: &str,
    series: impl FnOnce() -> sim_app::clip::Series,
    actions: &mut Vec<Action>,
) {
    save_menu_with(drawn, model, title, x_label, series, actions, |_, _, _| ());
}

/// `save_menu` with entries of the plot's own on top, given where along the plot the click was.
fn save_menu_with<R>(
    drawn: &egui_plot::PlotResponse<R>,
    model: &Model,
    title: &str,
    x_label: &str,
    series: impl FnOnce() -> sim_app::clip::Series,
    actions: &mut Vec<Action>,
    own: impl FnOnce(&mut Ui, f64, &mut Vec<Action>),
) {
    use sim_app::clip;
    let response = &drawn.response;
    let mut series = Some(series);
    // Where the menu was opened: the pointer is on its way to an entry by then.
    let opened_at = response.id.with("menu-at");
    if response.secondary_clicked()
        && let Some(at) = response.interact_pointer_pos()
    {
        response.ctx.data_mut(|d| d.insert_temp(opened_at, drawn.transform.value_from_position(at).x));
    }
    response.context_menu(|ui| {
        own(ui, ui.data(|d| d.get_temp(opened_at)).unwrap_or(0.0), actions);
        for (all, key) in [(true, "ui-copy-plot"), (false, "ui-copy-cursor")] {
            if ui.button(model.tr.tr(key)).clicked()
                && let Some(series) = series.take()
            {
                let at = ui.data(|d| d.get_temp(opened_at)).unwrap_or(0.0);
                let rows =
                    if all { clip::series(x_label, &series()) } else { clip::nearest(x_label, title, &series(), at) };
                ui.copy_text(clip::table(&rows, model.units.comma));
                ui.close();
            }
        }
        for (png, key) in [(false, "ui-plot-save-svg"), (true, "ui-plot-save-png")] {
            if ui.button(model.tr.tr(key)).clicked()
                && let Some(series) = series.take()
            {
                let plot = sim_components::report::Plot {
                    title: title.to_string(),
                    x_label: x_label.to_string(),
                    y_label: title.to_string(),
                    series: series(),
                };
                actions.push(Action::SavePlot(png, plot, response.rect));
                ui.close();
            }
        }
    });
}

/// The mark of what the background is still working out for what is shown, or for the machine that is to be shown (which
/// can be called off); not for what is there at once.
pub(crate) fn catching_up(ui: &mut Ui, model: &Model, actions: &mut Vec<Action>) {
    if model.catching_up().is_none_or(|since| since.elapsed().as_millis() < 200) {
        return;
    }
    let opening = model.opening().is_some();
    let hint = model.tr.tr(if opening { "ui-opening" } else { "ui-catching-up" }).to_string();
    ui.spinner().on_hover_text(&hint);
    if opening && ui.button(model.tr.tr("ui-job-cancel")).on_hover_text(hint).clicked() {
        actions.push(Action::Cancel(JobRef::Opening));
    }
}

/// How a kept run's lines are drawn, by its place in the store: the motors keep their colours, the runs differ in
/// the line.
fn run_style(run: usize) -> (LineStyle, f32) {
    match run % 4 {
        0 => (LineStyle::Solid, 1.8),
        1 => (LineStyle::dashed_dense(), 1.5),
        2 => (LineStyle::dotted_dense(), 1.8),
        _ => (LineStyle::dashed_loose(), 1.2),
    }
}

/// The kept runs in the bottom panel: per quantity every shown run's lines (each motor in its colour, each run in its
/// line style), and under it each run less the reference on the same time. All plots share the time axis and cursor.
fn runs_view(ui: &mut Ui, model: &Model, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let plots = model.run_plots();
    if plots.is_empty() {
        ui.label(RichText::new(tr("ui-runs-none")).color(dim()));
        return;
    }
    let per_row = ((ui.available_width() / 420.0).floor() as usize).clamp(1, 4);
    ScrollArea::vertical().id_salt("run-scopes").show(ui, |ui| {
        for chunk in plots.chunks(per_row) {
            ui.columns(per_row, |columns| {
                for (found, ui) in chunk.iter().zip(columns.iter_mut()) {
                    for (lines, title, height) in [
                        (&found.lines, found.title.clone(), 150.0),
                        (&found.differences, format!("{} · {}", found.title, tr("ui-runs-difference")), 100.0),
                    ] {
                        if lines.is_empty() {
                            continue;
                        }
                        ui.label(RichText::new(&title).strong());
                        let drawn = plot(("runs", &title))
                            .height(height)
                            .link_axis("runs", [true, false])
                            .link_cursor("runs", [true, false])
                            .x_axis_label(tr("ui-time"))
                            .show(ui, |plot| {
                                for line in lines {
                                    let (style, width) = run_style(line.run);
                                    let color = colours()[line.motor % colours().len()];
                                    shapes(plot, &line.points, color);
                                    plot.line(
                                        Line::new(&line.name, line.points.iter().copied().collect::<PlotPoints>())
                                            .color(color)
                                            .style(style)
                                            .width(width),
                                    );
                                }
                            });
                        save_menu(
                            &drawn,
                            model,
                            &title,
                            &tr("ui-time"),
                            || lines.iter().map(|l| (l.name.clone(), l.points.clone(), false)).collect(),
                            actions,
                        );
                    }
                }
            });
            ui.add_space(4.0);
        }
    });
}

/// The runs tab: keep the live window or the ghost's, record the cycle of another config or machine, and the kept runs
/// with their key figures side by side.
fn runs(ui: &mut Ui, model: &Model, inputs: &mut Inputs, ghost: bool, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    ui.label(RichText::new(tr("ui-runs-intro")).color(dim()));
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("ui-runs-keep-live")).on_hover_text(tr("ui-runs-keep-live-hint")).clicked() {
            actions.push(Action::KeepLive);
        }
        let keep_ghost = ui.add_enabled(ghost, egui::Button::new(tr("ui-runs-keep-ghost")));
        if keep_ghost.on_disabled_hover_text(tr("ui-runs-keep-ghost-none")).clicked() {
            actions.push(Action::KeepGhost);
        }
    });
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("ui-runs-set")).on_hover_text(tr("ui-runs-set-hint"));
        ui.add(TextEdit::singleline(&mut inputs.run_set).desired_width(260.0));
        ui.label(tr("ui-runs-file")).on_hover_text(tr("ui-runs-file-hint"));
        ui.add(TextEdit::singleline(&mut inputs.run_file).desired_width(200.0));
        if ui.button(tr("ui-runs-record")).clicked() {
            actions.push(Action::RecordRun);
        }
        if model.recording_runs() {
            ui.spinner();
        }
    });
    if model.runs.is_empty() {
        ui.label(RichText::new(tr("ui-runs-none")).color(dim()));
        return;
    }
    ui.separator();
    // A row per run: shown, reference, its line, forget, and its label in the room left.
    for (i, run) in model.runs.iter().enumerate() {
        ui.horizontal(|ui| {
            let mut shown = model.runs.shown(i);
            if named(ui.checkbox(&mut shown, ""), &tr("ui-runs-shown")).on_hover_text(tr("ui-runs-shown")).changed() {
                actions.push(Action::RunShown(i, shown));
            }
            if named(ui.radio(model.runs.reference() == i, ""), &tr("ui-run-reference"))
                .on_hover_text(tr("ui-run-reference"))
                .clicked()
            {
                actions.push(Action::RunReference(i));
            }
            let (style, _) = run_style(i);
            let line = match style {
                LineStyle::Solid => "——",
                LineStyle::Dotted { .. } => "· · ·",
                _ => "- - -",
            };
            ui.label(RichText::new(line).color(dim()));
            if named(ui.small_button("×"), &tr("ui-runs-remove")).on_hover_text(tr("ui-runs-remove")).clicked() {
                actions.push(Action::RemoveRun(i));
            }
            ui.add(Label::new(&run.label).wrap());
        });
    }
    if let Some(rows) = model.runs_table() {
        ui.strong(tr("ui-runs-figures"));
        table(ui, model, "runs-figures", &rows, None);
    }
}

/// A table of the model, drawn as it is: the header weak, numbers and words as they
/// are. Long names wrap, so that the last column stays inside the panel. With `pick`, every row starts with
/// a button under that label, which reports the row. Below it a button that copies it.
fn table(ui: &mut Ui, model: &Model, id: &str, table: &Table, mut pick: Option<(&str, &mut dyn FnMut(usize))>) {
    ScrollArea::horizontal().id_salt(id).show(ui, |ui| {
        // A table with a button has the most columns, and so the narrowest.
        Grid::new(id).striped(true).max_col_width(if pick.is_some() { 150.0 } else { 230.0 }).show(ui, |ui| {
            for (i, row) in table.iter().enumerate() {
                match (&mut pick, i) {
                    (Some(_), 0) => drop(ui.label("")),
                    (Some((label, picked)), _) if ui.small_button(*label).clicked() => picked(i - 1),
                    _ => {}
                }
                for (j, cell) in row.iter().enumerate() {
                    match (i, j, cell.split_once('\t')) {
                        (0, _, _) => ui.weak(cell),
                        (_, _, Some((text, why))) => ui.weak(text).on_hover_text(numbers::shown(why)),
                        _ => ui.label(numbers::shown(cell)),
                    };
                }
                ui.end_row();
            }
        });
    });
    copy_button(ui, model, "ui-copy-table", || table.clone());
}

/// A small button that copies `rows` as text (`clip::table`), worked out when it is clicked.
pub fn copy_button(ui: &mut Ui, model: &Model, key: &str, rows: impl FnOnce() -> Table) {
    let button = egui::Button::new(RichText::new(model.tr.tr(key)).small().color(dim())).small().frame(false);
    if ui.add(button).on_hover_text(model.tr.tr("ui-copy-hint")).clicked() {
        ui.copy_text(sim_app::clip::table(&rows(), model.units.comma));
    }
}

/// The heading of a result, marked where the result is of a config that has changed since.
fn heading(ui: &mut Ui, model: &Model, key: &str, kind: Analysis) {
    ui.horizontal_wrapped(|ui| {
        ui.strong(model.tr.tr(key));
        if model.outdated(kind) {
            ui.colored_label(ink(noted()), model.tr.tr("ui-analysis-outdated"));
        }
    });
}

/// What shows a background job under way: the spinner alone while it has not counted anything, then a bar of its runs
/// done of planned `width` points wide (the figures on hover where it is narrow), and a button that cancels it.
/// Nothing where the job is not running.
pub(crate) fn job_bar(ui: &mut Ui, model: &Model, job: JobRef, width: f32, actions: &mut Vec<Action>) {
    let Some((done, total)) = model.job_counts(job) else { return };
    ui.spinner();
    if total > 0 {
        let text = format!("{done} / {total}");
        let bar = egui::ProgressBar::new((done as f32 / total as f32).min(1.0)).desired_width(width);
        ui.add(if width >= 100.0 { bar.text(text.clone()) } else { bar }).on_hover_text(text);
    }
    if ui.small_button(model.tr.tr("ui-job-cancel")).clicked() {
        actions.push(Action::Cancel(job));
    }
}

/// The button that starts a computation, or the job's progress while it runs.
fn run_button(ui: &mut Ui, model: &Model, key: &str, kind: Analysis, actions: &mut Vec<Action>) {
    if model.running(kind) {
        job_bar(ui, model, JobRef::Analysis(kind), 110.0, actions);
    } else if ui.button(model.tr.tr(key)).clicked() {
        actions.push(Action::RunAnalysis(kind));
    }
}

/// What the command line computes about the cycle, as tables: the loads and the checks against the
/// parts' limits, which uncertain values matter most, and a shorter cycle that still passes.
fn analysis(ui: &mut Ui, model: &Model, inputs: &mut Inputs, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let tables = model.cycle_tables();
    let (ranking, optimised) = (model.sensitivity_table(), model.optimised_table());
    ui.horizontal_wrapped(|ui| {
        run_button(ui, model, "ui-analysis-run-cycle", Analysis::Cycle, actions);
        ui.checkbox(&mut inputs.bands, tr("ui-analysis-bands"));
        named(ui.add_enabled(inputs.bands, drag(&mut inputs.samples).range(0..=1000)), &tr("ui-analysis-samples"))
            .on_hover_text(tr("ui-analysis-samples-hint"));
        ui.label(tr("ui-analysis-samples"));
        ui.add_enabled(inputs.bands, Checkbox::new(&mut inputs.worst, tr("ui-analysis-worst")))
            .on_hover_text(tr("ui-analysis-worst-hint"));
        ui.checkbox(&mut inputs.numerics, tr("ui-analysis-numerics")).on_hover_text(tr("report-numerics-text"));
        run_button(ui, model, "ui-analysis-run-sensitivity", Analysis::Sensitivity, actions);
        run_button(ui, model, "ui-analysis-run-optimise", Analysis::Optimise, actions);
        if (!tables.is_empty() || ranking.is_some() || optimised.is_some()) && ui.button(tr("ui-clear")).clicked() {
            actions.push(Action::CloseAnalysis);
        }
    });
    let banded = if model.band_samples > 0 { "ui-analysis-sampled" } else { "ui-analysis-banded" };
    for (rows, key) in tables.iter().zip(["ui-analysis-cycle", "ui-analysis-motors", "ui-analysis-verdicts", banded]) {
        heading(ui, model, key, Analysis::Cycle);
        table(ui, model, key, rows, None);
    }
    if let Some(rows) = model.worst_table() {
        heading(ui, model, "ui-analysis-worst-corners", Analysis::Cycle);
        table(ui, model, "ui-analysis-worst-corners", &rows, None);
    }
    if let Some(rows) = model.numerics_table() {
        heading(ui, model, "report-numerics", Analysis::Cycle);
        table(ui, model, "report-numerics", &rows, None);
    } else if !tables.is_empty() {
        ui.weak(tr("ui-analysis-numerics-unchecked"));
    }
    if model.bands.is_some() || model.insight.band_runs.is_some() || model.bands_tracing() {
        crate::views::band_plots(ui, model, actions);
    }
    points(ui, model, actions);
    if let Some(rows) = &ranking {
        heading(ui, model, "ui-analysis-sensitivity", Analysis::Sensitivity);
        table(ui, model, "ui-analysis-sensitivity", rows, None);
    }
    if let Some(rows) = &optimised {
        heading(ui, model, "ui-analysis-optimised", Analysis::Optimise);
        table(ui, model, "ui-analysis-optimised", rows, None);
        optimised_front(ui, model);
        if ui.button(tr("ui-analysis-apply")).clicked() {
            actions.push(Action::ApplyOptimised);
        }
    }
}

/// The optimiser's front: energy per cycle against cycle time of the settings no other one beats (in cycle time, energy
/// and peak utilisation at once), the result marked by a vertical line.
fn optimised_front(ui: &mut Ui, model: &Model) {
    let Some((points, result)) = model.optimised_front() else { return };
    let tr = |key: &str| model.tr.tr(key).to_string();
    ui.label(tr("ui-optimised-front"));
    plot("optimised-front")
        .height(160.0)
        .x_axis_label(tr("ui-analysis-cycle-time"))
        .y_axis_label(tr("ui-optimised-energy"))
        .show(ui, |plot| {
            plot.points(Points::new(tr("ui-optimised-front"), points).color(colours()[0]).radius(3.0));
            plot.vline(VLine::new(tr("ui-optimised-result"), result).color(colours()[1]));
        });
}

/// Each motor's name in its colour, as a key over a plot of one line per motor: a legend in the plot covered the traces.
fn motor_keys(ui: &mut Ui, model: &Model) {
    let name = |m: &sim_core::MotorInfo| model.tr.tr(m.key).to_string();
    let keys: Vec<_> = model
        .session
        .motors
        .iter()
        .enumerate()
        .map(|(k, m)| (name(m), colours()[k % colours().len()], false))
        .collect();
    key_row(ui, &keys);
}

/// What the lines of the plot below are, each in its colour, dashed ones marked so: in place of a legend in the plot,
/// which would cover the lines.
pub fn key_row(ui: &mut Ui, keys: &[(String, Color32, bool)]) {
    ui.horizontal_wrapped(|ui| {
        for (label, color, dashed) in keys {
            // Each name whole on its line: the row wraps between names, not inside one.
            let line = if *dashed { "- -" } else { "—" };
            let text = RichText::new(format!("{line}{} {label}", glyph(*color))).color(*color);
            ui.add(Label::new(text).wrap_mode(TextWrapMode::Extend));
        }
    });
}

/// A colour scale as a bar between two labels.
pub fn scale_bar(ui: &mut Ui, low: &str, high: &str, color: impl Fn(f32) -> [f32; 3]) {
    ui.horizontal(|ui| {
        ui.weak(low);
        let (rect, _) = ui.allocate_exact_size(vec2(160.0, 12.0), Sense::hover());
        const STEPS: usize = 40;
        for i in 0..STEPS {
            let [r, g, b] = color((i as f32 + 0.5) / STEPS as f32).map(|c| (c.clamp(0.0, 1.0) * 255.0) as u8);
            let left = rect.left() + rect.width() * i as f32 / STEPS as f32;
            let piece = Rect::from_min_max(
                [left, rect.top()].into(),
                [left + rect.width() / STEPS as f32 + 0.5, rect.bottom()].into(),
            );
            ui.painter().rect_filled(piece, 0.0, Color32::from_rgb(r, g, b));
        }
        ui.weak(high);
    });
}

/// The effect views: the parts of each motor's torque, live over the scopes' window and over the analysed cycle;
/// where the energy of the analysed cycle went; per friction contact its curve of steady sliding with the point
/// it is at now; the temperatures; the belt sections; and the comparison of the cycle with an effect on and off.
fn effects(ui: &mut Ui, model: &Model, inputs: &mut Inputs, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    run_button(ui, model, "ui-analysis-run-cycle", Analysis::Cycle, actions);
    let lines = model.breakdown_lines();
    if !lines.is_empty() {
        ui.horizontal_wrapped(|ui| {
            ui.strong(tr("ui-effects-breakdown"));
            ui.weak(tr("ui-effects-breakdown-hint"));
        });
    }
    for (title, parts) in lines {
        ui.label(&title);
        let keys: Vec<_> =
            parts
                .iter()
                .enumerate()
                .map(|(i, (label, _))| {
                    if i == TOTAL { (label.clone(), Color32::GRAY, true) } else { (label.clone(), colours()[i], false) }
                })
                .collect();
        key_row(ui, &keys);
        let drawn = plot(("breakdown", &title))
            .height(150.0)
            .link_axis("scopes", [true, false])
            .link_cursor("scopes", [true, false])
            .x_axis_label(tr("ui-time"))
            .show(ui, |plot| {
                for (i, (label, points)) in parts.iter().enumerate() {
                    // The torque itself, which the parts add up to, dashed.
                    let line = Line::new(label, points.clone());
                    if i != TOTAL {
                        shapes(plot, points, colours()[i]);
                    }
                    plot.line(if i == TOTAL {
                        line.color(Color32::GRAY).style(LineStyle::dashed_dense()).width(1.5)
                    } else {
                        line.color(colours()[i]).width(1.6)
                    });
                }
            });
        save_menu(&drawn, model, &title, &tr("ui-time"), || series(&parts), actions);
    }
    for (rows, key) in
        [(model.breakdown_table(), "ui-effects-breakdown-cycle"), (model.budget_table(), "ui-effects-budget")]
    {
        if let Some(rows) = rows {
            heading(ui, model, key, Analysis::Cycle);
            table(ui, model, key, &rows, None);
        }
    }
    sankey(ui, model);
    let views = model.friction_views();
    if !views.is_empty() {
        ui.horizontal_wrapped(|ui| {
            ui.strong(tr("ui-effects-friction"));
            ui.weak(tr("ui-effects-friction-hint"));
        });
    }
    for view in views {
        ui.label(&view.title);
        let mut keys: Vec<_> = view
            .curves
            .iter()
            .enumerate()
            .map(|(i, (label, _))| (label.clone(), colours()[(i + 1) % colours().len()], i > 0))
            .collect();
        keys.push((tr("ui-effects-now"), colours()[0], false));
        key_row(ui, &keys);
        // Powers of five on the speed axis: with powers of ten a speed limit of 0.8 m/s has no labelled tick but 0.
        plot(("friction", &view.title))
            .height(180.0)
            .x_grid_spacer(log_grid_spacer(5))
            .x_axis_label(tr(if view.rotary { "ui-effects-speed-rotary" } else { "ui-effects-speed" }))
            .y_axis_label(tr(if view.rotary { "ui-effects-torque" } else { "ui-effects-force" }))
            .show(ui, |plot| {
                for (i, (label, points)) in view.curves.into_iter().enumerate() {
                    // The friction force solid, its parts dashed.
                    let color = colours()[(i + 1) % colours().len()];
                    shapes(plot, &points, color);
                    let line = Line::new(label, points).color(color);
                    plot.line(if i == 0 { line.width(2.0) } else { line.style(LineStyle::dashed_dense()).width(1.0) });
                }
                if let Some(now) = view.now {
                    plot.points(Points::new(tr("ui-effects-now"), vec![now]).color(colours()[0]).radius(5.0));
                }
            });
        table(ui, model, &format!("friction-{}", view.title), &view.table, None);
    }
    thermal(ui, model, actions);
    belt(ui, model, actions);
    compare(ui, model, inputs, actions);
}

/// The energy budget as a flow diagram (`Model::budget_flows`), drawn with the painter: from the supply (and the stores
/// that gave energy back) on the left to what the electrical side lost and the shaft work in the middle, and from the
/// shaft work on to what the machine lost or stored on the right; each band as wide as its energy. A bar too thin for
/// its name has it in the tooltip, and in the table above.
fn sankey(ui: &mut Ui, model: &Model) {
    let Some(columns) = model.budget_flows() else { return };
    let total: f64 = columns[0].iter().map(|(_, e)| e).sum();
    if !(total > 0.0) {
        return;
    }
    heading(ui, model, "ui-effects-flow", Analysis::Cycle);
    let most = columns.iter().map(|c| c.len()).max().unwrap_or(1);
    let (width, height) = (ui.available_width().min(660.0), 260.0_f32.max(most as f32 * 8.0));
    let (rect, response) = ui.allocate_exact_size(vec2(width, height), Sense::hover());
    let painter = ui.painter_at(rect);
    // Three columns of bars with a gap between bars, scaled so that the column with the most bars fills the height.
    let (bar, gap) = (10.0, 4.0);
    let scale = (height - gap * (most as f32 - 1.0)) / total as f32;
    let xs = [rect.left(), rect.left() + (width - bar) / 2.0, rect.right() - bar];
    // Each bar's top and bottom, stacked from the top.
    let stacks: Vec<Vec<(f32, f32)>> = columns
        .iter()
        .map(|column| {
            let mut top = rect.top();
            column
                .iter()
                .map(|(_, e)| {
                    let span = (top, top + *e as f32 * scale);
                    top = span.1 + gap;
                    span
                })
                .collect()
        })
        .collect();
    let colors = [colours()[0], colours()[2], colours()[3]];
    // The bands from the bars of column `from` to those of column `from + 1`: the energy taken in their order, a band
    // per pair of bars it joins.
    let bands = |from: usize, sources: &[(f32, f32)], targets: &[(f32, f32)]| {
        let (x0, x1) = (xs[from] + bar, xs[from + 1]);
        let (mut s, mut s_used) = (0, 0.0f32);
        for &(top, bottom) in targets {
            let (mut need, mut t) = (bottom - top, top);
            while need > 1e-3 && s < sources.len() {
                let (s_top, s_bottom) = sources[s];
                let take = need.min(s_bottom - s_top - s_used);
                let (a, b) = (s_top + s_used, t);
                // An S between the two ends; strips across it, since a band that bends is not convex.
                let edge =
                    |f: f32, y0: f32, y1: f32| egui::pos2(x0 + (x1 - x0) * f, y0 + (y1 - y0) * f * f * (3.0 - 2.0 * f));
                const STEPS: usize = 24;
                for k in 0..STEPS {
                    let (f, g) = (k as f32 / STEPS as f32, (k + 1) as f32 / STEPS as f32);
                    let quad =
                        vec![edge(f, a, b), edge(g, a, b), edge(g, a + take, b + take), edge(f, a + take, b + take)];
                    painter.add(egui::Shape::convex_polygon(quad, colors[from].gamma_multiply(0.45), Stroke::NONE));
                }
                (need, t, s_used) = (need - take, t + take, s_used + take);
                if s_bottom - s_top - s_used <= 1e-3 {
                    (s, s_used) = (s + 1, 0.0);
                }
            }
        }
    };
    bands(0, &stacks[0], &stacks[1]);
    if let Some(&shaft) = stacks[1].last() {
        bands(1, &[shaft], &stacks[2]);
    }
    let Some((load, _, _)) = &model.cycle_report else { return };
    let duration = load.duration;
    let supply = load.budget.as_ref().map_or(0.0, |b| b.supply);
    for (c, (column, stack)) in columns.iter().zip(&stacks).enumerate() {
        for ((label, energy), &(top, bottom)) in column.iter().zip(stack) {
            painter.rect_filled(
                Rect::from_min_max(egui::pos2(xs[c], top), egui::pos2(xs[c] + bar, bottom.max(top + 1.0))),
                0.0,
                colors[c],
            );
            let mut text = format!("{label} · {}", model.tr.tr_arg("ui-effects-flow-energy", &short(*energy)));
            if duration > 0.0 && duration.is_finite() {
                let power = model.tr.tr_arg("ui-effects-flow-power", &short(*energy / duration));
                text.push_str(&format!(" · {power}"));
            }
            if supply > 0.0 {
                text.push_str(&format!(" · {} %", short(100.0 * energy / supply)));
            }
            if response.hover_pos().is_some_and(|p| {
                (top - 2.0..=bottom + 2.0).contains(&p.y) && (xs[c] - 4.0..=xs[c] + bar + 4.0).contains(&p.x)
            }) {
                response.clone().on_hover_text(text.clone());
            }
            // The name over the bands where the bar is tall enough for a line, cut to the room between two columns:
            // left of the middle and right bars, at their middle, and right of the left ones at their foot, below the
            // middle column's names.
            if bottom - top >= 11.0 {
                let mut job =
                    egui::text::LayoutJob::simple_singleline(text, FontId::proportional(sized(11.0)), chalk());
                job.wrap = egui::text::TextWrapping::truncate_at_width(xs[1] - xs[0] - bar - 6.0);
                let galley = painter.layout_job(job);
                let size = galley.size();
                let at = match c {
                    0 => egui::pos2(xs[c] + bar + 3.0, bottom - 8.0 - size.y / 2.0),
                    _ => egui::pos2(xs[c] - 3.0 - size.x, (top + bottom - size.y) / 2.0),
                };
                painter.galley(at, galley, chalk());
            }
        }
    }
    if let Some(b) = &load.budget
        && duration > 0.0
        && duration.is_finite()
    {
        let mut items = b.rows.iter().filter(|r| r.energy != 0.0).collect::<Vec<_>>();
        items.sort_by(|a, b| b.energy.abs().total_cmp(&a.energy.abs()));
        ui.collapsing(model.tr.tr("ui-effects-average-power"), |ui| {
            Grid::new("mean-power").striped(true).show(ui, |ui| {
                for item in items {
                    ui.label(format!("{} · {}", model.tr.tr(&item.owner_key), model.tr.tr(&item.quantity_key)));
                    ui.monospace(model.tr.tr_arg("ui-effects-flow-power", &short(item.energy / duration)));
                    ui.end_row();
                }
            });
        });
    }
}

/// The temperatures of windings, gearboxes and guides over the scopes' window, the table of where they are and settle,
/// and the scale the 3D view colours them by.
fn thermal(ui: &mut Ui, model: &Model, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let view = model.thermal_view();
    ui.separator();
    ui.horizontal_wrapped(|ui| {
        ui.strong(tr("ui-effects-thermal"));
        ui.weak(tr(if view.off { "ui-effects-thermal-off" } else { "ui-effects-thermal-hint" }));
    });
    key_row(
        ui,
        &view
            .lines
            .iter()
            .zip(colours().iter().cycle())
            .map(|((label, _), color)| (label.clone(), *color, false))
            .collect::<Vec<_>>(),
    );
    let drawn = plot("thermal")
        .height(150.0)
        .link_axis("scopes", [true, false])
        .link_cursor("scopes", [true, false])
        .x_axis_label(tr("ui-time"))
        .y_axis_label(tr("ui-effects-rise"))
        .show(ui, |plot| {
            for ((label, points), color) in view.lines.iter().zip(colours().iter().cycle()) {
                shapes(plot, points, *color);
                plot.line(Line::new(label, points.clone()).color(*color).width(1.8));
            }
        });
    save_menu(&drawn, model, &tr("ui-effects-rise"), &tr("ui-time"), || series(&view.lines), actions);
    table(ui, model, "thermal", &view.table, None);
    ui.horizontal(|ui| {
        scale_bar(ui, &tr("ui-effects-cold"), &tr("ui-effects-rated"), heat_color);
        let [r, g, b] = heat_color(2.0).map(|c| (c * 255.0) as u8);
        ui.colored_label(Color32::from_rgb(r, g, b), format!("■ {}", tr("ui-effects-above")));
    });
}

/// Tension and stretch of each belt section over the scopes' window, against pretension and rating, the table of the
/// newest sample, and the scale the 3D view colours the belt by.
fn belt(ui: &mut Ui, model: &Model, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let Some(view) = model.belt_view() else { return };
    ui.separator();
    ui.horizontal_wrapped(|ui| {
        ui.strong(tr("ui-effects-belt"));
        ui.weak(tr("ui-effects-belt-hint"));
    });
    let mut keys: Vec<_> = view
        .tension
        .iter()
        .zip(colours().iter().cycle())
        .map(|((label, _), color)| (label.clone(), *color, false))
        .collect();
    // The rating is in the table, not in the plot: at five times the pretension it would flatten the lines.
    keys.push((tr("ui-effects-pretension"), Color32::GRAY, true));
    ui.label(&view.titles[0]);
    key_row(ui, &keys);
    let drawn = plot("belt-tension")
        .height(150.0)
        .link_axis("scopes", [true, false])
        .link_cursor("scopes", [true, false])
        .x_axis_label(tr("ui-time"))
        .show(ui, |plot| {
            for ((label, points), color) in view.tension.iter().zip(colours().iter().cycle()) {
                shapes(plot, points, *color);
                plot.line(Line::new(label, points.clone()).color(*color).width(1.8));
            }
            plot.hline(
                HLine::new(tr("ui-effects-pretension"), view.pretension)
                    .color(Color32::GRAY)
                    .style(LineStyle::dashed_dense()),
            );
        });
    save_menu(&drawn, model, &view.titles[0], &tr("ui-time"), || series(&view.tension), actions);
    ui.label(&view.titles[1]);
    let drawn = plot("belt-stretch")
        .height(130.0)
        .link_axis("scopes", [true, false])
        .link_cursor("scopes", [true, false])
        .x_axis_label(tr("ui-time"))
        .show(ui, |plot| {
            for ((label, points), color) in view.stretch.iter().zip(colours().iter().cycle()) {
                shapes(plot, points, *color);
                plot.line(Line::new(label, points.clone()).color(*color).width(1.8));
            }
        });
    save_menu(&drawn, model, &view.titles[1], &tr("ui-time"), || series(&view.stretch), actions);
    table(ui, model, "belt", &view.table, None);
    // The 3D view's belt colour: from no tension through pretension (the belt's own colour) to twice the pretension.
    scale_bar(ui, &view.scale[0], &view.scale[1], |f| part_color(sim_core::scene::BELT_COLOR, 2.0 * f - 1.0, None));
}

/// The cycle with one effect on and off: the effect and the quantity to overlay, the overlay (off dashed) and the
/// difference per line.
fn compare(ui: &mut Ui, model: &Model, inputs: &mut Inputs, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let view = model.compare_view();
    ui.separator();
    ui.horizontal_wrapped(|ui| {
        ui.strong(tr("ui-effects-compare"));
        ui.weak(tr("ui-effects-compare-hint"));
    });
    ui.horizontal_wrapped(|ui| {
        let effect_label = |name: &str| tr(&format!("effect-{name}"));
        room_for_list(ui, 180.0);
        ui.label(tr("ui-effects-effect"));
        ComboBox::from_id_salt("compare-effect")
            .selected_text(effect_label(&inputs.compare_effect))
            .width(180.0)
            .show_ui(ui, |ui| {
                for (path, key, _) in model.effects() {
                    ui.selectable_value(&mut inputs.compare_effect, path["effects.".len()..].to_string(), tr(&key));
                }
            });
        room_for_list(ui, 140.0);
        ui.label(tr("ui-effects-quantity"));
        ComboBox::from_id_salt("compare-quantity").selected_text(tr(&inputs.compare_quantity)).width(140.0).show_ui(
            ui,
            |ui| {
                for scope in &model.scopes {
                    let chosen = [&inputs.compare_quantity, &inputs.compare_unit] == [&scope.quantity_key, &scope.unit];
                    let label = format!("{} [{}]", tr(&scope.quantity_key), scope.unit);
                    if ui.selectable_label(chosen, label).clicked() {
                        (inputs.compare_quantity, inputs.compare_unit) =
                            (scope.quantity_key.clone(), scope.unit.clone());
                    }
                }
            },
        );
        run_button(ui, model, "ui-effects-run-compare", Analysis::Compare, actions);
        if view.is_some() && ui.button(tr("ui-clear")).clicked() {
            actions.push(Action::Clear(Analysis::Compare));
        }
    });
    let Some(view) = view else { return };
    ui.horizontal_wrapped(|ui| {
        ui.label(format!("{} · {}", view.effect, view.title));
        if model.outdated(Analysis::Compare) {
            ui.colored_label(ink(noted()), tr("ui-analysis-outdated"));
        }
    });
    let mut keys: Vec<_> = view
        .lines
        .iter()
        .zip(colours().iter().cycle())
        .map(|((label, ..), color)| (label.clone(), *color, false))
        .collect();
    keys.push((tr("ui-effects-off"), Color32::GRAY, true));
    key_row(ui, &keys);
    let drawn = plot("compare").height(170.0).x_axis_label(tr("ui-time")).show(ui, |plot| {
        for ((label, on, off), color) in view.lines.iter().zip(colours().iter().cycle()) {
            shapes(plot, on, *color);
            shapes(plot, off, *color);
            plot.line(Line::new(label, on.clone()).color(*color).width(1.8));
            plot.line(Line::new(label, off.clone()).color(*color).style(LineStyle::dashed_dense()).width(1.2));
        }
    });
    save_menu(
        &drawn,
        model,
        &view.title,
        &tr("ui-time"),
        || {
            let off = |label: &str| format!("{label} · {}", tr("ui-effects-off"));
            let lines = view.lines.iter();
            lines.flat_map(|(l, on, o)| [(l.clone(), on.clone(), false), (off(l), o.clone(), false)]).collect()
        },
        actions,
    );
    table(ui, model, "compare", &view.table, None);
}

/// Where the torque itself is among the breakdown's lines, after its parts.
const TOTAL: usize = 4;

/// The config file: open one for the machine shown, or save the config as edited; and the parts it names,
/// typed by name.
fn config(ui: &mut Ui, model: &Model, inputs: &mut Inputs, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("ui-path-file"));
        ui.add(TextEdit::singleline(&mut inputs.config_file).desired_width(260.0));
        for (key, action) in [
            ("ui-config-open", Action::OpenConfig(false)),
            ("ui-config-save", Action::SaveConfig(false)),
            ("ui-config-open-dialog", Action::OpenConfig(true)),
            ("ui-config-save-dialog", Action::SaveConfig(true)),
        ] {
            if ui.button(tr(key)).clicked() {
                actions.push(action);
            }
        }
        if ui.button(tr("ui-new-machine")).clicked() {
            inputs.new_machine = Some(sim_app::model::NewMachine::new(0));
        }
        if ui.button(tr("schematic-open")).on_hover_text(tr("schematic-open-hint")).clicked() {
            actions.push(Action::Draw(sim_app::model::Draw::Open(true)));
        }
        if ui.button(tr("schematic-build")).on_hover_text(tr("schematic-build-tip")).clicked() {
            actions.push(Action::Draw(sim_app::model::Draw::Open(false)));
        }
        let report = ui
            .add_enabled(!model.report_running(), egui::Button::new(tr("ui-report-export")))
            .on_hover_text(tr("ui-report-export-hint"));
        if report.clicked() {
            actions.push(Action::ExportReport);
        }
        job_bar(ui, model, JobRef::Report, 110.0, actions);
        if ui.button(tr("ui-cad-export")).on_hover_text(tr("ui-cad-export-hint")).clicked() {
            actions.push(Action::ExportCad);
        }
        if ui.button(tr("ui-export-for")).on_hover_text(tr("ui-export-for-hint")).clicked() {
            actions.push(Action::ExportFor);
        }
        if ui.button(tr("ui-fmu-export")).on_hover_text(tr("ui-fmu-export-hint")).clicked() {
            actions.push(Action::OpenFmu);
        }
        job_bar(ui, model, JobRef::Fmu, 110.0, actions);
        ui.menu_button(tr("ui-linear-export"), |ui| {
            for (key, friction) in [("ui-linear-none", Friction::None), ("ui-linear-stuck", Friction::Stuck)] {
                if ui.button(tr(key)).clicked() {
                    actions.push(Action::ExportLinear(friction));
                    ui.close();
                }
            }
        })
        .response
        .on_hover_text(tr("ui-linear-export-hint"));
    });
    parts_fields(ui, model, Some(&model.config), &mut inputs.parts);
    if ui.button(tr("ui-parts-apply")).clicked() {
        actions.push(Action::ApplyParts);
    }
    let list = model.parts();
    if !list.is_empty()
        && let sim_components::report::Block::Table(head, rows) = sim_components::report::parts_table(&list, &model.tr)
    {
        ui.label(tr("report-parts")).on_hover_text(tr("report-parts-text"));
        table(
            ui,
            model,
            "parts-list",
            &std::iter::once(head).chain(rows.into_iter().map(|(row, _)| row)).collect(),
            None,
        );
    }
    drive_parameters(ui, model, inputs);
}

/// The drive settings with the SINAMICS parameter each goes into, worked out while the list is open.
fn drive_parameters(ui: &mut Ui, model: &Model, inputs: &mut Inputs) {
    use sim_components::parameters::{Family, table_text};
    let tr = |key: &str| model.tr.tr(key).to_string();
    egui::CollapsingHeader::new(tr("parameters-title")).id_salt("parameters").show(ui, |ui| {
        ui.horizontal(|ui| {
            ui.label(tr("ui-parameters-family"));
            ui.radio_value(&mut inputs.family, None, tr("ui-parameters-own"));
            ui.radio_value(&mut inputs.family, Some(Family::S120), tr("ui-parameters-s120"));
            ui.radio_value(&mut inputs.family, Some(Family::S210), tr("ui-parameters-s210"));
        });
        match model.drive_parameters() {
            None => drop(ui.spinner()),
            Some(Err((key, detail))) => drop(ui.label(model.tr.tr_arg(key, &detail))),
            Some(Ok(rows)) => {
                table(ui, model, "parameters-list", &table_text(&rows, &model.tr), None);
                ui.add(Label::new(RichText::new(tr("parameters-note")).color(dim())).wrap());
            }
        }
    });
}

/// The parts by name, as `[parts]` has them (the first of `PARTS`, as many as `parts` has), each also picked from the
/// catalogue. Of the kinds after the axis those `config` has a place for or names; `None` for a machine not yet made.
fn parts_fields(ui: &mut Ui, model: &Model, config: Option<&sim_core::Config>, parts: &mut [String]) {
    use sim_components::catalog;
    let tr = |key: &str| model.tr.tr(key).to_string();
    // Each name over its field: flowed in a row, a label wrapped to the end of the line before its field and read as
    // the name of the field before it.
    // Each also from the catalogue's articles that fit what is named before it: the supply's motors and drives, the
    // motor's gearboxes. Typing stays; a belt of another width than the list's is typed (it is interpolated).
    let (motor_name, supply_name) = (parts[0].clone(), parts[1].clone());
    for (kind, field) in PARTS.into_iter().zip(parts.iter_mut()) {
        let has_place = |kind: &str| match kind {
            "beam" => config.is_some_and(|c| c.get("beam.bending_stiffness_nm2").is_ok()),
            _ => config.is_some_and(|c| catalog::has_place(c, kind)),
        };
        if !["motor", "motor_supply", "gearbox", "drive", "belt", "axis"].contains(&kind)
            && !has_place(kind)
            && field.is_empty()
        {
            continue;
        }
        let key = match kind {
            "motor_supply" => "ui-search-supply".to_string(),
            "gearbox" | "axis" => format!("ui-search-{kind}"),
            _ => format!("ui-parts-{kind}"),
        };
        let name = ui.label(tr(&key));
        let articles = || -> Vec<String> {
            let strings = |names: Vec<&'static str>| names.into_iter().map(String::from).collect();
            match kind {
                "motor" => strings(match config {
                    Some(config) => catalog::articles_for(config, &supply_name),
                    None => catalog::motor_articles_for(&supply_name),
                }),
                "motor_supply" => strings(catalog::supplies().to_vec()),
                "gearbox" => catalog::gearboxes_for_motor(&motor_name, ""),
                "drive" => strings(catalog::drives_for(&supply_name).into_iter().map(|(name, ..)| name).collect()),
                "belt" => catalog::belt_names(),
                "axis" => catalog::axis_names(),
                "beam" => catalog::profiles().iter().map(|p| p.name.to_string()).collect(),
                _ => strings(catalog::element_names(kind)),
            }
        };
        ui.horizontal(|ui| {
            ui.add(TextEdit::singleline(&mut *field).desired_width((ui.available_width() - 110.0).max(60.0)))
                .labelled_by(name.id);
            catalogue_list(ui, model, &key, field, articles);
        });
    }
}

/// The dialog's values and parts, of a family whose template is read.
fn new_machine_fields(ui: &mut Ui, model: &Model, form: &mut sim_app::model::NewMachine) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    ui.strong(tr("ui-new-values"));
    let wrong = form.numbers().err();
    let family = &sim_app::model::FAMILIES[form.family];
    let height = 0.4 * ui.ctx().content_rect().height();
    ScrollArea::vertical().id_salt("new-scroll").max_height(height).show(ui, |ui| {
        Grid::new("new-values").num_columns(2).show(ui, |ui| {
            for (i, (field, text)) in family.fields().iter().zip(form.values.iter_mut()).enumerate() {
                let label = model.new_machine_label(field);
                let name = if wrong == Some(i) {
                    ui.colored_label(ink(over_limit()), format!("{} {label}", sign(over_limit())))
                } else {
                    ui.label(label.as_str())
                };
                ui.add(TextEdit::singleline(text).desired_width(90.0)).labelled_by(name.id);
                ui.end_row();
            }
        });
    });
    ui.strong(tr("ui-new-parts"));
    // A delta has no belt: its belt and belt axis stay the template's.
    let shown = if family.belt() { 6 } else { 4 };
    parts_fields(ui, model, None, &mut form.parts[..shown]);
}

/// The "New machine" dialog over everything else while `inputs.new_machine` holds it: a family, its main values (each
/// with its unit and range, marked where it is out of it), a name and the parts from the catalogue. Create makes and
/// opens the machine (`Action::NewMachine`); Cancel, Escape or a click beside it closes the dialog.
pub fn new_machine(ctx: &egui::Context, model: &Model, actions: &mut Vec<Action>) {
    use sim_app::model::{FAMILIES, NewMachine};
    let Some(mut form) = model.inputs.new_machine.clone() else { return };
    let tr = |key: &str| model.tr.tr(key).to_string();
    let mut close = false;
    let shown = egui::Modal::new("new-machine".into()).show(ctx, |ui| {
        ui.set_width(560.0);
        ui.heading(tr("ui-new-title"));
        ui.label(RichText::new(tr("ui-new-intro")).color(dim()));
        ui.add_space(4.0);
        ui.horizontal(|ui| {
            ui.label(tr("ui-new-family"));
            ComboBox::from_id_salt("new-family").selected_text(tr(FAMILIES[form.family].key)).width(330.0).show_ui(
                ui,
                |ui| {
                    for (i, family) in FAMILIES.iter().enumerate() {
                        if ui.selectable_label(form.family == i, tr(family.key)).clicked() && form.family != i {
                            form = NewMachine { name: form.name.clone(), ..NewMachine::new(i) };
                        }
                    }
                },
            );
        });
        ui.horizontal(|ui| {
            ui.label(tr("ui-new-name"));
            ui.add(TextEdit::singleline(&mut form.name).hint_text(tr("ui-new-name-hint")).desired_width(330.0));
        });
        let filled = form.fill();
        if !filled {
            ui.spinner();
        }
        if filled {
            new_machine_fields(ui, model, &mut form);
        }
        ui.add_space(6.0);
        ui.horizontal(|ui| {
            if ui.add_enabled(filled && form.numbers().is_ok(), egui::Button::new(tr("ui-new-create"))).clicked() {
                actions.push(Action::NewMachine);
            }
            close |= ui.button(tr("ui-new-cancel")).clicked();
        });
    });
    close |= shown.should_close();
    let mut inputs = model.inputs.clone();
    inputs.new_machine = (!close).then_some(form);
    if inputs != model.inputs {
        actions.push(Action::Inputs(inputs));
    }
}

/// A drop-down of the catalogue's `articles` (worked out only while it is open: the lists are long) with a field to
/// narrow them by what is typed; picking one puts it in `field`. `id` tells the lists apart.
fn catalogue_list(ui: &mut Ui, model: &Model, id: &str, field: &mut String, articles: impl FnOnce() -> Vec<String>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    ComboBox::from_id_salt(("catalogue", id))
        .selected_text(tr("ui-parts-catalogue"))
        .width(100.0)
        // Clicking the filter field must not close the list; a pick closes it.
        .close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside)
        .show_ui(ui, |ui| {
            let kept = ui.id().with("filter");
            let mut filter: String = ui.data_mut(|d| d.get_temp(kept)).unwrap_or_default();
            ui.add(TextEdit::singleline(&mut filter).hint_text(tr("ui-parts-catalogue-hint")).desired_width(220.0));
            let wanted = filter.trim().to_lowercase();
            ui.data_mut(|d| d.insert_temp(kept, filter));
            ScrollArea::vertical().max_height(240.0).show(ui, |ui| {
                let found = articles().into_iter().filter(|name| name.to_lowercase().contains(&wanted));
                // The first hundred: a list of thousands only slows the window, and typing narrows it.
                for name in found.take(100) {
                    if ui.selectable_label(*field == name, &name).clicked() {
                        *field = name;
                        ui.close();
                    }
                }
            });
        });
}

/// A path from a file: planned, run by the machine and analysed, with the planned path drawn.
fn path(ui: &mut Ui, model: &Model, inputs: &mut Inputs, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let tables = model.path_tables();
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("ui-path-file"));
        ui.add(TextEdit::singleline(&mut inputs.path_file).desired_width(260.0));
        ui.radio_value(&mut inputs.path_timed, false, tr("ui-path-lines"));
        ui.radio_value(&mut inputs.path_timed, true, tr("ui-path-timed"));
        // Poses at times are timed already.
        ui.add_enabled(!inputs.path_timed, Checkbox::new(&mut inputs.time_optimal, tr("ui-path-time-optimal")));
        run_button(ui, model, "ui-path-run", Analysis::Path, actions);
        if !tables.is_empty() && ui.button(tr("ui-clear")).clicked() {
            actions.push(Action::Clear(Analysis::Path));
        }
    });
    if !inputs.path_timed {
        ui.horizontal_wrapped(|ui| {
            let mut own = inputs.path_frame.is_some();
            if ui.checkbox(&mut own, tr("ui-path-frame")).on_hover_text(tr("ui-path-frame-hint")).changed() {
                inputs.path_frame = own.then_some([0.0; 6]);
            }
            if let Some(frame) = &mut inputs.path_frame {
                for (i, (value, name)) in frame.iter_mut().zip(["x", "y", "z", "rx", "ry", "rz"]).enumerate() {
                    let (speed, unit) = if i < 3 { (0.001, " m") } else { (0.5, "°") };
                    ui.label(name);
                    ui.add(drag(value).speed(speed).suffix(unit));
                }
            }
        });
        if inputs.path_file.to_ascii_lowercase().ends_with(".dxf") {
            ui.horizontal_wrapped(|ui| {
                let mut own = inputs.path_drawing.is_some();
                if ui.checkbox(&mut own, tr("ui-path-drawing")).on_hover_text(tr("ui-path-drawing-hint")).changed() {
                    inputs.path_drawing = own.then_some([0.1, 0.0]);
                }
                if let Some([speed, lift]) = &mut inputs.path_drawing {
                    ui.label(tr("ui-path-drawing-speed"));
                    ui.add(drag(speed).speed(0.005).range(1e-4..=100.0).suffix(" m/s"));
                    ui.label(tr("ui-path-drawing-lift"));
                    ui.add(drag(lift).speed(0.001).suffix(" m"));
                }
            });
        }
    }
    for note in model.path_run.iter().flat_map(|run| &run.notes) {
        ui.label(note);
    }
    if let Some((across, up, points)) = model.path_plot() {
        heading(ui, model, "ui-path-planned", Analysis::Path);
        let plot = plot("path-planned").height(200.0).x_axis_label(&across).y_axis_label(up);
        // Two axes of the machine are drawn to the same scale, so that a circle is one.
        let plot = if model.session.axes.len() > 1 { plot.data_aspect(1.0) } else { plot };
        let drawn = plot.show(ui, |plot| {
            plot.line(Line::new(tr("ui-path-planned"), points.clone()).color(colours()[1]).width(1.8))
        });
        let series = || vec![(tr("ui-path-planned"), points.clone(), false)];
        save_menu(&drawn, model, &tr("ui-path-planned"), &across, series, actions);
    }
    crate::views::path_colouring(ui, model, inputs);
    for (rows, key) in tables.iter().zip(["ui-path-result", "ui-analysis-motors", "ui-analysis-verdicts"]) {
        heading(ui, model, key, Analysis::Path);
        table(ui, model, &format!("path-{key}"), rows, None);
    }
    torque_speed(ui, model, Analysis::Path, actions);
    workspace(ui, model, inputs);
    search_views::move_maps(ui, model, inputs, actions);
}

/// The workspace map: a horizontal slice through what the machine reaches, at a height the slider chooses, each node
/// coloured by the condition number of the kinematics there (dark where the motors move the tool equally well every
/// way, light towards a singularity, red beyond the rated limit), faint where the machine does not go (outside its
/// working envelope or beyond a joint's stop) and empty out of reach. The travel range is outlined. Only for a machine
/// that tells its condition (`Machine::condition`).
fn workspace(ui: &mut Ui, model: &Model, inputs: &mut Inputs) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let Some(slice) = model.workspace_slice(61) else { return };
    ui.separator();
    ui.horizontal_wrapped(|ui| {
        ui.strong(tr("ui-workspace"));
        ui.weak(tr("ui-workspace-hint"));
    });
    let axes = &model.session.axes;
    let mut z = slice.z;
    if ui
        .add(slide(&mut z, slice.heights.0..=slice.heights.1).text(format!("{} [{}]", tr(axes[2].key), axes[2].unit)))
        .changed()
    {
        inputs.workspace_z = Some(z);
    }
    // By the condition number, or by the largest acceleration in the worst direction: dark where the machine does
    // best, light where it does worst, the same way round for both.
    use sim_app::insight::WorkspaceColour;
    ui.horizontal(|ui| {
        ui.radio_value(&mut inputs.workspace_by, WorkspaceColour::Condition, tr("quantity-condition-number"));
        ui.radio_value(&mut inputs.workspace_by, WorkspaceColour::Acceleration, tr("ui-workspace-acceleration"))
            .on_hover_text(tr("ui-workspace-acceleration-hint"));
    });
    let gone = |k: &usize| slice.nodes[*k].1;
    let top = (0..slice.nodes.len()).filter(gone).map(|k| slice.acceleration[k]).fold(0.0, f64::max);
    let side = ui.available_width().min(360.0);
    let map = search_views::GridMap::draw(ui, side, (slice.x, slice.y), slice.n, |k| {
        let (condition, goes) = slice.nodes[k];
        if !condition.is_finite() {
            return None;
        }
        let color = workspace_color(inputs.workspace_by, condition, slice.acceleration[k], (slice.limit, top));
        Some(if goes { color } else { color.gamma_multiply(0.3) })
    });
    let travel = Rect::from_two_pos(map.place(axes[0].min, axes[1].min), map.place(axes[0].max, axes[1].max));
    ui.painter_at(map.rect).rect_stroke(travel, 0.0, Stroke::new(1.0, chalk()), egui::StrokeKind::Middle);
    let unit = |i: usize| format!("{} [{}]", tr(axes[i].key), axes[i].unit);
    map.label_axes(ui, unit(0), unit(1));
    if let Some((i, j)) = map.hovered() {
        let condition = slice.nodes[j * slice.n + i].0;
        let shown = if condition.is_finite() { short(condition) } else { tr("ui-workspace-out-of-reach") };
        let acceleration = slice.acceleration[j * slice.n + i];
        let reached = if acceleration.is_finite() {
            format!(", {} {} {}", tr("ui-workspace-acceleration"), short(acceleration), tr("unit-m-per-s2"))
        } else {
            String::new()
        };
        map.response.clone().on_hover_text(format!(
            "{} {}, {} {}: {} {shown}{reached}",
            tr(axes[0].key),
            short(map.at(slice.x, i)),
            tr(axes[1].key),
            short(map.at(slice.y, j)),
            tr("quantity-condition-number")
        ));
    }
    workspace_scale(ui, model, inputs.workspace_by, (slice.limit, top));
    ui.weak(tr("ui-workspace-faint"));
}

/// The colour of a place in the workspace, on the map and on the body in the 3D view: by the condition number, up to the
/// rated `limit` and red above it, or by the acceleration, down from the best there is, `top`.
pub fn workspace_color(
    by: sim_app::insight::WorkspaceColour,
    condition: f64,
    acceleration: f64,
    (limit, top): (f64, f64),
) -> Color32 {
    let share = match by {
        sim_app::insight::WorkspaceColour::Acceleration => 1.0 - acceleration / top.max(1e-12),
        _ if condition > limit => return over_limit(),
        _ => condition.ln() / limit.ln(),
    };
    let [r, g, b] = trail_color(share as f32).map(|c| (c.clamp(0.0, 1.0) * 255.0) as u8);
    Color32::from_rgb(r, g, b)
}

/// The scale of `workspace_color` with the values at its ends.
fn workspace_scale(ui: &mut Ui, model: &Model, by: sim_app::insight::WorkspaceColour, (limit, top): (f64, f64)) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    ui.horizontal(|ui| {
        if by == sim_app::insight::WorkspaceColour::Acceleration {
            let unit = tr("unit-m-per-s2");
            scale_bar(ui, &format!("{} {unit}", short(top)), &format!("0 {unit}"), trail_color);
        } else {
            scale_bar(ui, "1", &short(limit), trail_color);
            ui.colored_label(ink(over_limit()), format!("{} {}", sign(over_limit()), tr("ui-workspace-above")));
        }
    });
}

/// A drive trace from a file, replayed through the simulator, and what it says the config should be.
fn trace(ui: &mut Ui, model: &Model, inputs: &mut Inputs, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let tables = model.trace_tables();
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("ui-path-file"));
        ui.add(TextEdit::singleline(&mut inputs.trace_file).desired_width(260.0));
        ui.label(tr("ui-trace-map")).on_hover_text(tr("ui-trace-map-hint"));
        ui.add(TextEdit::singleline(&mut inputs.trace_map).desired_width(200.0));
        ui.checkbox(&mut inputs.trace_stiffness, tr("ui-trace-stiffness")).on_hover_text(tr("ui-trace-stiffness-hint"));
        run_button(ui, model, "ui-trace-run", Analysis::Trace, actions);
        if !tables.is_empty() && ui.button(tr("ui-clear")).clicked() {
            actions.push(Action::Clear(Analysis::Trace));
        }
    });
    for (rows, key) in tables.iter().zip(["ui-trace-replay", "ui-trace-fit", "ui-trace-identify"]) {
        heading(ui, model, key, Analysis::Trace);
        table(ui, model, key, rows, None);
    }
    for line in model.trace_advice() {
        ui.label(numbers::shown(&line));
    }
    let overlay = model.overlay();
    if !overlay.is_empty() {
        ui.horizontal_wrapped(|ui| {
            heading(ui, model, "ui-overlay", Analysis::Trace);
            ui.weak(tr("ui-overlay-dashed"));
            if ui.button(tr("ui-export")).clicked() {
                actions.push(Action::ExportOverlay);
            }
        });
    }
    if !overlay.is_empty() {
        motor_keys(ui, model);
    }
    let residual_below = !overlay.is_empty();
    for (key, motors) in overlay {
        // The speed in the unit chosen; drawn with the peaks kept: a trace may have a sample per 125 us for minutes.
        let (title, factor) = match *key {
            "ui-overlay-speed" if model.units.rpm => {
                (tr("ui-overlay-speed-rpm"), model.units.scale(sim_app::runs::Quantity::Speed.unit()).0)
            }
            _ => (tr(key), 1.0),
        };
        let line = |points: &Vec<[f64; 2]>| plot_line(points.len(), |n| [points[n][0], points[n][1] * factor]);
        let lines: Vec<_> =
            model.session.motors.iter().zip(motors).map(|(m, [a, b])| (tr(m.key), line(a), line(b))).collect();
        ui.strong(&title);
        let plot = plot(key).height(150.0).link_axis("overlay", [true, false]).link_cursor("overlay", [true, false]);
        let drawn = plot.x_axis_label(tr("ui-time")).show(ui, |plot| {
            for ((name, measured, simulated), color) in lines.iter().zip(colours().iter().cycle()) {
                shapes(plot, measured, *color);
                shapes(plot, simulated, *color);
                plot.line(Line::new(name, measured.clone()).color(*color).width(1.8));
                plot.line(Line::new(name, simulated.clone()).color(*color).style(LineStyle::dashed_dense()).width(1.2));
            }
        });
        save_menu(
            &drawn,
            model,
            &title,
            &tr("ui-time"),
            || {
                let measured =
                    lines.iter().map(|(n, m, _)| (format!("{n} · {}", tr("ui-run-measured")), m.clone(), false));
                let replayed =
                    lines.iter().map(|(n, _, s)| (format!("{n} · {}", tr("ui-run-replayed")), s.clone(), false));
                measured.chain(replayed).collect()
            },
            actions,
        );
    }
    if residual_below {
        crate::views::trace_residual(ui, model, actions);
    }
}

/// The operating points of the analysed cycle (`Analysis::Cycle`) or of the path that was run (`Analysis::Path`)
/// over each motor's own torque-speed chart (`views::analysis_torque_speed`).
fn torque_speed(ui: &mut Ui, model: &Model, kind: Analysis, actions: &mut Vec<Action>) {
    if model.points_plot(kind).is_some() {
        heading(ui, model, "ui-points", kind);
        crate::views::analysis_torque_speed(ui, model, &format!("ui-points-{}", kind as u8), kind, actions);
    }
}

/// The lines of a plot as the report's SVG takes them: name, points, drawn as a line.
fn series(lines: &[(String, Vec<[f64; 2]>)]) -> Vec<(String, Vec<[f64; 2]>, bool)> {
    lines.iter().map(|(name, points)| (name.clone(), points.clone(), false)).collect()
}

/// The operating points of the analysed cycle over the motors' torque-speed curves, and as a table.
fn points(ui: &mut Ui, model: &Model, actions: &mut Vec<Action>) {
    torque_speed(ui, model, Analysis::Cycle, actions);
    // Thousands of rows: only those in sight are made. Row 0 is the header.
    let Some((count, _)) = model.points_table(0..0) else { return };
    let height = ui.text_style_height(&bevy_egui::egui::TextStyle::Body) + ui.spacing().item_spacing.y;
    ScrollArea::vertical()
        .id_salt("points-table")
        .max_height(160.0)
        .auto_shrink([false, true])
        .min_scrolled_height(160.0)
        .show_rows(ui, height, count + 1, |ui, rows| {
            if let Some((_, shown)) = model.points_table(rows.start.saturating_sub(1)..rows.end.saturating_sub(1)) {
                let body = if rows.start == 0 { shown } else { shown[1..].to_vec() };
                table(ui, model, "points-rows", &body, None);
            }
        });
}

/// Frequency on a logarithmic axis: the plot runs over log10(f) and the ticks show f.
pub fn hertz(mark: GridMark, _: &std::ops::RangeInclusive<f64>) -> String {
    numbers::shown(format!("{:.3}", 10f64.powf(mark.value)).trim_end_matches('0').trim_end_matches('.'))
}

/// A phase over log10(f), unwrapped in both directions, so that a lag beyond half a turn does not jump to the top of the
/// plot, and with the first value in (-270, 90] as the loop view has it (`frequency::phases`).
fn phase_line(points: &[sim_components::analysis::SweepPoint]) -> Vec<[f64; 2]> {
    let unit = points.iter().map(|p| [p.phase_deg.to_radians().cos(), p.phase_deg.to_radians().sin()]);
    points.iter().zip(sim_app::frequency::phases(unit)).map(|(p, phase)| [p.frequency.log10(), phase]).collect()
}

/// The open-loop frequency response of the mechanics per motor, its resonance, and the belt stiffness fitted
/// to a measured response from a file.
fn sweep(ui: &mut Ui, model: &Model, inputs: &mut Inputs, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let found = model.sweep_table();
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("ui-sweep-from"));
        ui.add(drag(&mut inputs.sweep_from).speed(0.5).range(0.1..=10000.0));
        ui.label(tr("ui-sweep-to"));
        ui.add(drag(&mut inputs.sweep_to).speed(1.0).range(0.1..=10000.0));
        ui.label(tr("ui-sweep-count"));
        ui.add(drag(&mut inputs.sweep_count).range(2..=400));
        ui.label(tr("ui-sweep-amplitude"));
        ui.add(drag(&mut inputs.sweep_amplitude).speed(0.01).range(1e-4..=100.0));
        run_button(ui, model, "ui-sweep-run", Analysis::Sweep, actions);
        if found.is_some() && ui.button(tr("ui-clear")).clicked() {
            actions.push(Action::Clear(Analysis::Sweep));
        }
    });
    if let (Some(sweeps), Some(rows)) = (&model.sweeps, &found) {
        heading(ui, model, "ui-sweep-gain", Analysis::Sweep);
        motor_keys(ui, model);
        plot("sweep-gain").height(160.0).link_axis("sweep", [true, false]).x_axis_formatter(hertz).show(ui, |plot| {
            for ((motor, points), color) in model.session.motors.iter().zip(sweeps).zip(colours().iter().cycle()) {
                let line: Vec<[f64; 2]> = points.iter().map(|p| [p.frequency.log10(), 20.0 * p.gain.log10()]).collect();
                shapes(plot, &line, *color);
                plot.line(Line::new(tr(motor.key), line).color(*color).width(1.8));
            }
        });
        ui.strong(format!("{} [°], {} [{}]", tr("ui-tuning-phase"), tr("ui-tuning-frequency"), tr("unit-hz")));
        plot("sweep-phase").height(120.0).link_axis("sweep", [true, false]).x_axis_formatter(hertz).show(ui, |plot| {
            for ((motor, points), color) in model.session.motors.iter().zip(sweeps).zip(colours().iter().cycle()) {
                let line = phase_line(points);
                shapes(plot, &line, *color);
                plot.line(Line::new(tr(motor.key), line).color(*color).width(1.8));
            }
        });
        heading(ui, model, "ui-sweep-found", Analysis::Sweep);
        table(ui, model, "ui-sweep-found", rows, None);
        for line in model.sweep_notes() {
            ui.label(numbers::shown(&line));
        }
    }
    ui.separator();
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("ui-sweep-file"));
        ui.add(TextEdit::singleline(&mut inputs.sweep_file).desired_width(260.0));
        ui.label(tr("ui-sweep-motor"));
        for (i, motor) in model.session.motors.iter().enumerate() {
            ui.radio_value(&mut inputs.sweep_motor, i, tr(motor.key));
        }
        run_button(ui, model, "ui-sweep-fit-run", Analysis::SweepFit, actions);
        if model.sweep_fit.is_some() && ui.button(tr("ui-clear")).clicked() {
            actions.push(Action::Clear(Analysis::SweepFit));
        }
    });
    if let Some(rows) = model.sweep_fit_table() {
        heading(ui, model, "ui-sweep-fit", Analysis::SweepFit);
        table(ui, model, "ui-sweep-fit", &rows, None);
    }
    if let Some(line) = model.sweep_fit_advice() {
        ui.label(numbers::shown(&line));
    }
}

/// Tuning help: step response and closed-loop frequency response of one axis's position loop,
/// measured on a copy of the machine with the parameters as they are now.
fn tuning(ui: &mut Ui, model: &Model, actions: &mut Vec<Action>) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    {
        ui.horizontal_wrapped(|ui| {
            for (i, axis) in model.session.axes.iter().enumerate() {
                if ui.selectable_label(i == model.tuning_axis, tr(axis.key)).clicked() {
                    actions.push(Action::TuningAxis(i));
                }
            }
            if model.tuning_running() {
                job_bar(ui, model, JobRef::Tuning, 110.0, actions);
            } else if ui.button(tr("ui-tuning-run")).clicked() {
                actions.push(Action::RunTuning);
            }
            if model.tuning.is_some() && ui.button(tr("ui-clear")).clicked() {
                actions.push(Action::CloseTuning);
            }
        });
        let Some(result) = &model.tuning else { return };
        let Some(axis) = model.session.axes.get(result.axis) else { return };
        let (scale, prefix) = display_scale(result.step.size, axis.unit);
        ui.strong(format!("{} · {} [{prefix}{}]", tr(axis.key), tr("ui-tuning-step"), axis.unit));
        ui.horizontal_wrapped(|ui| {
            let values = [
                ("ui-tuning-rise", result.step.rise_time * 1e3, tr("unit-ms")),
                ("ui-tuning-overshoot", result.step.overshoot * 100.0, tr("unit-percent")),
                ("ui-tuning-settling", result.step.settling_time * 1e3, tr("unit-ms")),
                ("ui-tuning-bandwidth", result.bandwidth.unwrap_or(f64::NAN), tr("unit-hz")),
            ];
            for (key, value, unit) in values {
                ui.weak(tr(key));
                ui.monospace(numbers::shown(&format!("{value:.1} {unit}")));
            }
        });
        plot("tuning-step").height(150.0).x_axis_label(tr("ui-time")).show(ui, |plot| {
            let size = result.step.size * scale;
            let end = result.step.trace.last().map_or(0.0, |p| p.0);
            plot.line(
                Line::new(tr("quantity-position-setpoint"), vec![[0.0, 0.0], [0.0, size], [end, size]])
                    .style(LineStyle::dashed_dense())
                    .color(Color32::GRAY),
            );
            let points: Vec<[f64; 2]> = result.step.trace.iter().map(|(t, y)| [*t, y * scale]).collect();
            plot.line(Line::new(tr("quantity-position"), points).color(colours()[1]).width(1.8));
        });
        ui.strong(format!("{} · {} [{}]", tr(axis.key), tr("ui-tuning-gain"), tr("unit-db")));
        plot("tuning-gain").height(130.0).link_axis("tuning", [true, false]).x_axis_formatter(hertz).show(ui, |plot| {
            let limit = [result.response.first(), result.response.last()]
                .map(|p| [p.map_or(0.0, |p| p.frequency.log10()), -3.0]);
            plot.line(
                Line::new(format!("-3 {}", tr("unit-db")), limit.to_vec())
                    .style(LineStyle::dashed_dense())
                    .color(Color32::GRAY),
            );
            let points: Vec<[f64; 2]> =
                result.response.iter().map(|p| [p.frequency.log10(), 20.0 * p.gain.log10()]).collect();
            plot.line(Line::new(tr("ui-tuning-gain"), points).color(colours()[0]).width(1.8));
        });
        ui.strong(format!(
            "{} · {} [°], {} [{}]",
            tr(axis.key),
            tr("ui-tuning-phase"),
            tr("ui-tuning-frequency"),
            tr("unit-hz")
        ));
        plot("tuning-phase").height(110.0).link_axis("tuning", [true, false]).x_axis_formatter(hertz).show(
            ui,
            |plot| {
                plot.line(
                    Line::new(tr("ui-tuning-phase"), phase_line(&result.response)).color(colours()[2]).width(1.8),
                );
            },
        );
        modes_plot(ui, model, result);
    }
}

/// The modes the machine reports over the stroke of the tuning axis, the other axes at the start pose, under the shaper
/// frequencies configured (dashed): to choose them, or to see whether `effects.shaper_follows_pose` is worth it. Nothing
/// where the machine reports no mode.
fn modes_plot(ui: &mut Ui, model: &Model, result: &sim_app::model::Tuning) {
    let tr = |key: &str| model.tr.tr(key).to_string();
    let count = result.modes.iter().map(|(_, modes)| modes.len()).max().unwrap_or(0);
    let Some(axis) = model.session.axes.get(result.axis).filter(|_| count > 0) else { return };
    ui.strong(format!("{} [{}] · {} [{}]", tr("ui-tuning-modes"), tr("unit-hz"), tr(axis.key), axis.unit));
    let mut keys: Vec<_> = (0..count)
        .map(|i| (format!("{} {}", tr("ui-tuning-mode"), i + 1), colours()[i % colours().len()], false))
        .collect();
    keys.push((tr("ui-tuning-shaper"), Color32::GRAY, true));
    key_row(ui, &keys);
    plot("tuning-modes").height(150.0).show(ui, |plot| {
        for (key, i) in [("ui-tuning-shaper", 1), ("ui-tuning-shaper2", 2)] {
            let path = if i == 1 { "profile.shaper_frequency_hz" } else { "profile.shaper2_frequency_hz" };
            if let Some(hz) = model.config.f64(path).ok().filter(|hz| *hz > 0.0) {
                plot.hline(HLine::new(tr(key), hz).color(Color32::GRAY).style(LineStyle::dashed_dense()));
            }
        }
        for i in 0..count {
            let points: Vec<[f64; 2]> =
                result.modes.iter().filter_map(|(at, modes)| Some([*at, modes.get(i)?.hz])).collect();
            let color = colours()[i % colours().len()];
            shapes(plot, &points, color);
            plot.line(Line::new(format!("{} {}", tr("ui-tuning-mode"), i + 1), points).color(color).width(1.8));
        }
    });
}

#[cfg(test)]
mod contrast_tests {
    use super::*;

    /// By hand: black on white is 21 to 1. In both themes every text the panels write, the meaning colours among them,
    /// reads at 4.5 to 1 or better on the panel and on a button, a chosen entry too, and the edge of an empty check box
    /// at 3 to 1 on the light panel (the limits of WCAG 2.2).
    #[test]
    fn every_text_can_be_read_in_both_themes() {
        assert!((contrast(Color32::BLACK, Color32::WHITE) - 21.0).abs() < 1e-3);
        for light in [false, true] {
            let ctx = egui::Context::default();
            apply_theme(&ctx, PanelState { light, ..PanelState::default() });
            let visuals = ctx.global_style().visuals.clone();
            for (name, on) in [("panel", graphite()), ("button", machined())] {
                let inks = [planned(), measured(), over_limit(), passing(), noted()].map(ink);
                // Buttons carry the plain text alone.
                let others: Vec<_> = if name == "panel" { inks.into_iter().chain([dim()]).collect() } else { vec![] };
                for (i, text) in [chalk()].into_iter().chain(others).enumerate() {
                    let reads = contrast(text, on);
                    assert!(reads >= 4.5, "{:?}", (light, i, name, reads));
                }
            }
            assert!(contrast(visuals.selection.stroke.color, visuals.selection.bg_fill) >= 4.5, "{light}");
            if light {
                assert!(contrast(visuals.widgets.inactive.bg_stroke.color, graphite()) >= 3.0);
            }
        }
    }
}

#[cfg(test)]
mod palette_tests {
    use super::*;

    /// What a person sees of a linear colour: as it is, and without the red, the green or the blue cones (Machado,
    /// Oliveira and Fernandes 2009, at full strength).
    const SEEN: [[[f64; 3]; 3]; 4] = [
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        [[0.152286, 1.052583, -0.204868], [0.114503, 0.786281, 0.099216], [-0.003882, -0.048116, 1.051998]],
        [[0.367322, 0.860646, -0.227968], [0.280085, 0.672501, 0.047413], [-0.011820, 0.042940, 0.968881]],
        [[1.255528, -0.076749, -0.178779], [-0.078411, 0.930809, 0.147602], [0.004733, 0.691367, 0.303900]],
    ];

    /// CIE L*a*b* of `color` as `seen` (D65).
    fn lab(color: Color32, seen: &[[f64; 3]; 3]) -> [f64; 3] {
        let [r, g, b, _] = egui::Rgba::from(color).to_array().map(f64::from);
        let [r, g, b] = seen.map(|row| (row[0] * r + row[1] * g + row[2] * b).clamp(0.0, 1.0));
        let f = |t: f64| if t > 0.008856 { t.cbrt() } else { 7.787 * t + 16.0 / 116.0 };
        let x = f((0.4124 * r + 0.3576 * g + 0.1805 * b) / 0.95047);
        let y = f(0.2126 * r + 0.7152 * g + 0.0722 * b);
        let z = f((0.0193 * r + 0.1192 * g + 0.9505 * b) / 1.08883);
        [116.0 * y - 16.0, 500.0 * (x - y), 200.0 * (y - z)]
    }

    /// The least distance (CIE76) between two of `colors`, however they are seen.
    fn apart(colors: &[Color32]) -> f64 {
        let mut least = f64::INFINITY;
        for seen in &SEEN {
            for (i, a) in colors.iter().enumerate() {
                for b in &colors[..i] {
                    let (a, b) = (lab(*a, seen), lab(*b, seen));
                    least = least.min((0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt());
                }
            }
        }
        least
    }

    /// The palette for the colour blind keeps its colours apart for them, above all those that mean something; the usual
    /// one does not (its red and green come within 13, two owners within 4), which is why there is another.
    #[test]
    fn the_second_palette_is_told_apart_without_red_green_or_blue_cones() {
        let meaning = |p: &Palette| [p.planned, p.measured, p.over_limit, p.passing];
        let all = |p: &Palette| [&meaning(p)[..], &p.owners[..]].concat();
        // White on black is 100 apart, by definition.
        assert!((apart(&[Color32::WHITE, Color32::BLACK]) - 100.0).abs() < 0.1);
        assert!(apart(&meaning(&USUAL)) < 15.0 && apart(&all(&USUAL)) < 5.0);
        let (of_meaning, of_all) = (apart(&meaning(&DISTINCT)), apart(&all(&DISTINCT)));
        assert!(of_meaning > 35.0 && of_all > 19.0, "{of_meaning}, {of_all}");
    }

    /// Never the colour alone: with that palette each of the ten has a shape of its own on the lines and in the keys, and
    /// the verdicts have their signs in both.
    #[test]
    fn beside_every_colour_there_is_a_shape_or_a_sign() {
        let ctx = egui::Context::default();
        for distinct in [false, true] {
            apply_theme(&ctx, PanelState { distinct, ..PanelState::default() });
            let signs = [sign(over_limit()), sign(planned()), sign(passing())];
            assert!(signs.iter().all(|s| !s.is_empty()) && signs[0] != signs[1] && signs[1] != signs[2]);
            let colors = [&[planned(), measured(), over_limit(), passing()][..], &colours()[..]].concat();
            let glyphs: std::collections::BTreeSet<_> = colors.iter().map(|c| glyph(*c)).collect();
            assert_eq!(glyphs.len(), if distinct { 10 } else { 1 }, "{glyphs:?}");
        }
        apply_theme(&ctx, PanelState::default());
    }

    /// Every sign and shape is a letter the window's fonts have; one they lack is an empty box.
    #[test]
    fn the_fonts_have_every_sign() {
        let ctx = egui::Context::default();
        apply_theme(&ctx, PanelState { distinct: true, ..PanelState::default() });
        let colors = [&[planned(), measured(), over_limit(), passing()][..], &colours()[..]].concat();
        let mut signs: String = colors.iter().map(|c| glyph(*c)).chain(colors.iter().map(|c| sign(*c))).collect();
        signs += "⏸▶→⚙?×▾−–·";
        signs += &[include_str!("../i18n/en.ftl"), include_str!("../i18n/de.ftl")].concat().replace(['\n', '\r'], "");
        let _ = ctx.run_ui(egui::RawInput::default(), |ui| {
            let font = egui::TextStyle::Body.resolve(ui.style());
            let missing: Vec<char> = ui.ctx().fonts_mut(|f| {
                let mut font = f.fonts.font(&font.family);
                let known = font.characters();
                signs.chars().filter(|c| !known.contains_key(c)).collect()
            });
            assert!(missing.is_empty(), "{missing:?}");
        });
        apply_theme(&ctx, PanelState::default());
    }
}

#[cfg(test)]
mod phase_line_tests {
    use super::phase_line;
    use sim_components::analysis::SweepPoint;

    /// A first phase of -200 degrees (reported as +160 by the wrapped angle) stays at -200, in (-270, 90]; the next
    /// points follow it by the shortest step: 150 after 160 is -210, 170 after 150 is -190.
    #[test]
    fn the_first_phase_is_brought_into_minus_270_to_90() {
        let at = |frequency: f64, phase_deg: f64| SweepPoint { frequency, gain: 1.0, phase_deg };
        let line = phase_line(&[at(10.0, 160.0), at(20.0, 150.0), at(40.0, 170.0)]);
        let phases: Vec<f64> = line.iter().map(|p| p[1]).collect();
        for (got, want) in phases.iter().zip([-200.0, -210.0, -190.0]) {
            assert!((got - want).abs() < 1e-6, "{phases:?}");
        }
    }
}
