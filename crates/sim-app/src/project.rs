//! A project folder in the app (`sim_components::project`): its variants held to its requirements side by side, the
//! machine shown put in as a further one, a variant opened, and the offer written.

use crate::model::{Message, Model};
use sim_components::project::{Checked, Project};
use sim_machines::project;
use std::path::Path;

#[derive(Debug, Clone, PartialEq, Default, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct ProjectForm {
    pub folder: String,
    /// What the machine shown is called when it goes in as a variant.
    pub name: String,
}

/// The project as read, and each variant's check.
pub struct Opened {
    pub project: Project,
    pub checked: Vec<Checked>,
    pub differences: Result<Vec<Vec<sim_components::project::Difference>>, String>,
}

/// What the project tab asks for besides the check, which is a job of `search_views`.
#[derive(Debug, Clone, PartialEq)]
pub enum ProjectAction {
    /// The system's dialog asks for the folder.
    Pick,
    New,
    Add,
    /// A variant's status, one of `VARIANT_STATUS`.
    Status(usize, &'static str),
    /// The offer for a variant goes to a file the system's dialog asks for.
    Offer(usize),
}

fn wrong(e: String) -> Message {
    ("ui-project-wrong", e)
}

pub fn check(form: &ProjectForm) -> Result<Opened, Message> {
    let project = project::load(Path::new(form.folder.trim())).map_err(wrong)?;
    let checked = project.check();
    let differences = project.differences(0);
    Ok(Opened { project, checked, differences })
}

impl Model {
    pub fn new_project(&mut self) {
        let folder = self.inputs.project.folder.trim().to_string();
        let name = Path::new(&folder).file_name().map_or(String::new(), |n| n.to_string_lossy().into_owned());
        if name.is_empty() {
            return self.messages.push(("ui-project-no-folder", String::new()));
        }
        let made = project::new(Path::new(&folder), &name);
        self.messages.push(made.map_or_else(wrong, |path| ("ui-project-written", path.display().to_string())));
    }

    /// The machine shown as a further variant. True where it went in.
    pub fn add_to_project(&mut self) -> bool {
        let form = self.inputs.project.clone();
        let name = form.name.trim();
        let change = self.tr.tr_arg("project-change-added", name);
        let folder = Path::new(form.folder.trim());
        let added = project::add(folder, name, self.entry, &self.config_text, &self.config, &change);
        let ok = added.is_ok();
        self.messages.push(added.map_or_else(wrong, |path| ("ui-project-written", path.display().to_string())));
        ok
    }

    pub fn set_variant_status(&mut self, i: usize, status: &str) {
        let folder = self.inputs.project.folder.trim().to_string();
        let Some(opened) = &mut self.views.project else { return };
        let Some(name) = opened.project.variants.get(i).map(|v| v.name.clone()) else { return };
        let said = format!("{name}: {}", self.tr.tr(&format!("variant-status-{status}")));
        let change = self.tr.tr_arg("project-change-status", &said);
        let set = project::set_status(Path::new(&folder), &name, status, &change)
            .and_then(|()| project::load(Path::new(&folder)));
        match set {
            // A status changes no result: what was checked stays. A file edited since is another project.
            Ok(read) if read.variants.len() == opened.checked.len() => opened.project = read,
            Ok(_) => self.views.project = None,
            Err(e) => self.messages.push(wrong(e)),
        }
    }

    pub fn write_offer(&mut self, i: usize, path: &str) {
        let Some(Opened { project, checked, .. }) = &self.views.project else { return };
        let Some((variant, checked)) = project.variants.get(i).zip(checked.get(i)) else { return };
        let tr = crate::model::texts(self.lang, variant.entry);
        let (lang, path) = (self.lang, path.to_string());
        let report = project.offer(i, checked, lang, &tr).map_err(wrong);
        self.write_soon(move || {
            let bytes = report.and_then(|r| r.file(&path, lang).map_err(|e| (e.key(), e.detail().to_string())));
            vec![crate::practice::written(&path, bytes)]
        });
    }
}
