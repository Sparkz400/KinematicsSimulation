//! The app's logic without its window: the simulation session and the interface model.
//! `main.rs` and `ui.rs` draw it with Bevy and egui.

pub mod bvh;
pub mod cad;
pub mod clip;
pub mod crash;
pub mod design;
pub mod draft;
pub mod facets;
pub mod film;
pub mod formula;
pub mod frequency;
pub mod insight;
pub mod lesson;
pub mod line;
pub mod model;
pub mod numbers;
pub mod places;
pub mod practice;
pub mod project;
pub mod replay;
pub mod runs;
pub mod schematic;
pub mod scope_math;
pub mod search_views;
pub mod session;
pub mod settings;
pub mod simple;
pub mod slice;
pub mod terminal;
pub mod threads;
pub mod tracer;
pub mod video;

/// (language code, translation file contents) for the app's own labels.
pub static I18N: &[(&str, &str)] = &[("en", include_str!("../i18n/en.ftl")), ("de", include_str!("../i18n/de.ftl"))];

/// The panels' typeface: Atkinson Hyperlegible Next, the Braille Institute's, under the SIL Open Font License
/// (`assets/fonts/OFL.txt`). Its default weight, Regular, is the one drawn.
pub static FONT: &[u8] = include_bytes!("../assets/fonts/AtkinsonHyperlegibleNext.ttf");
