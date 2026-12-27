//! Components: belt span, friction contact, gearbox, rotary joint, motor, drive, profile generator, encoder. Know no machine.

/// (language code, translation file contents) for everything the components name.
pub static I18N: &[(&str, &str)] = &[
    ("en", include_str!("../i18n/en.ftl")),
    ("de", include_str!("../i18n/de.ftl")),
    ("en", include_str!("../i18n/import.en.ftl")),
    ("de", include_str!("../i18n/import.de.ftl")),
];

pub mod ability;
pub mod accuracy;
pub mod analysis;
pub mod balance;
pub mod base;
pub mod beam;
pub mod board;
pub mod cad;
pub mod calibrate;
pub mod cam;
pub mod carried;
pub mod catalog;
pub mod cell;
pub mod chain;
pub mod charts;
pub mod collision;
pub mod contact;
pub mod control;
pub mod conveyor;
mod coupling;
pub mod dataset;
pub mod design;
pub mod diagnose;
pub mod disturb;
pub mod domain;
pub mod drive;
pub mod dxf;
pub mod electrics;
pub mod error_budget;
pub mod explain;
pub mod export;
pub mod fallen;
pub mod fault;
pub mod fault_data;
pub mod finding;
pub mod frame;
pub mod full_physics;
pub mod gear_bench;
pub mod grasp;
pub mod gripper;
pub mod identify;
pub mod import;
pub mod induction;
pub mod inject;
pub mod joint;
pub mod learn;
pub mod lengths;
pub mod letting_go;
pub mod line;
pub mod linear;
pub mod liquid;
mod loop_search;
pub mod loose;
pub mod marks;
pub mod measure;
pub mod mech;
pub mod milling;
pub mod mimo;
pub mod motor_faults;
pub mod motor_fit;
pub mod networks;
pub mod numerics;
pub mod order;
pub mod parameters;
pub mod part_friction;
pub mod parts;
pub mod path;
pub mod pattern;
pub mod performance;
pub mod pick;
pub mod platform;
pub mod pneumatic;
pub mod posterior;
pub mod practice;
pub mod press;
pub mod process;
pub mod profile;
pub mod program;
pub mod project;
pub mod provenance;
pub mod reach;
pub mod report;
pub mod rigid;
pub mod route;
pub mod safety;
pub mod screen;
pub mod search;
pub mod sensitivity;
pub mod shaper;
pub mod shapes;
pub mod shell;
pub mod sim;
pub mod simple;
pub mod space;
pub mod stand;
pub mod step;
pub mod stepper;
mod stepper_foc;
pub mod stop;
pub mod strength;
pub mod study;
pub mod switches;
pub mod synthesis;
pub mod task;
pub mod tolerances;
pub mod tool_changer;
pub mod trace;
pub mod transmission;
pub mod tune;
pub mod uncertainty;
pub mod wear;
pub mod why;

pub use control::{Command, CommandError, Controller, LimitViolation, StopCategory, check_limits};
pub use coupling::{Outside, What, Worn, all_modes, attachment_modes, join_modes};
pub use drive::DriveMode;
pub use sim::{Contact, Sim, Snapshot, config_hint, load_config, schema, set_config, set_config_text};

/// Refuses each of `effects` (`effects.<name>`) switched on in `cfg` (`error-effect-not-modelled`): switches a machine's
/// config has with the others of its crate but that this machine does not model, so that one turned on is not silently
/// without effect.
pub fn refuse_unmodelled(cfg: &sim_core::Config, effects: &[&str]) -> Result<(), sim_core::ConfigError> {
    match effects.iter().find(|e| cfg.bool(&format!("effects.{e}")) == Ok(true)) {
        Some(e) => Err(sim_core::ConfigError::Part("error-effect-not-modelled", format!("effects.{e}"))),
        None => Ok(()),
    }
}
