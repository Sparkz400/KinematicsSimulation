//! Task, line and project files: the input as each of them. The files they name are looked for in a folder there is not.
#![no_main]

use libfuzzer_sys::fuzz_target;
use sim_machines::{line_parts, project};
use std::path::Path;

fuzz_target!(|text: &str| {
    let nowhere = Path::new("no-such-folder");
    let _ = sim_components::task::Task::parse(text);
    let _ = sim_components::line::Line::parse(text, &|m, c, s| line_parts(nowhere, m, c, s));
    let none = |name: &str| Err(name.to_string());
    let _ = sim_components::project::Project::parse(text, &|m, c, s| project::variant(nowhere, m, c, s), &none);
});
