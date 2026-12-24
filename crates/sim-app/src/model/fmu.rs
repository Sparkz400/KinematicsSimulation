//! The machine shown as an FMU (`sim_fmi`), alone or in an Asset Administration Shell: what the "Export FMU" dialog asks
//! for, what the FMU will hold, and the job that writes it.

use super::{Job, Message, Model, Progress, answer};
use sim_components::analysis::check_cancelled;
use std::path::Path;
use std::sync::Arc;

/// What the "Export FMU" dialog asks for.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct FmuForm {
    /// FMI 3.0, else 2.0.
    pub fmi3: bool,
    /// Who stands for the FMU, the version of the model and the licence it is given under; what is empty is left out.
    pub author: String,
    pub version: String,
    pub licence: String,
    /// The file that says who makes the machine (`examples/shell.toml`), for the Asset Administration Shell.
    pub shell: String,
}

/// The file to write.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Package {
    Fmu,
    /// An Asset Administration Shell with the FMU in it.
    Shell,
}

impl Package {
    pub fn extension(self) -> &'static str {
        match self {
            Self::Fmu => "fmu",
            Self::Shell => "aasx",
        }
    }
}

/// What the FMU will hold: its variables, or why the machine cannot be exported.
pub type Content = Result<Vec<sim_fmi::Variable>, Message>;

#[derive(Default)]
pub(super) struct Export {
    /// The variables being worked out for the dialog, and the last found.
    look: Option<Job<Vec<sim_fmi::Variable>>>,
    content: Option<Content>,
    job: Option<Job<Message>>,
}

impl Export {
    /// Takes over the export under way of the machine left; its dialog closes with it.
    pub(super) fn keep(&mut self, left: Self) {
        self.job = left.job;
    }

    pub(super) fn running(&self) -> bool {
        self.look.is_some() || self.job.is_some()
    }

    pub(super) fn progress(&self) -> Option<Arc<Progress>> {
        self.job.as_ref().map(|job| job.progress.clone())
    }

    /// Takes in what the jobs have answered; what there is to say of a file written or not.
    pub(super) fn poll(&mut self) -> Option<Message> {
        if let Some(found) = self.look.as_ref().and_then(answer) {
            (self.look, self.content) = (None, Some(found));
        }
        let said = self.job.as_ref().and_then(answer)?;
        self.job = None;
        Some(said.unwrap_or_else(|message| message))
    }
}

/// The FMU's binary, which lies beside the program.
fn library() -> Result<(String, Vec<u8>), Message> {
    sim_fmi::own_library().map_err(|e| ("ui-fmu-library", e))
}

fn said(e: sim_core::ConfigError) -> Message {
    (e.key(), e.detail().to_string())
}

impl Model {
    /// Opens the "Export FMU" dialog; what the FMU will hold is worked out in the background, for the machine is built for it.
    pub fn open_fmu(&mut self) {
        self.inputs.fmu.get_or_insert_default();
        let (entry, config, lang) = (self.entry, self.config.clone(), self.lang);
        self.fmu.content = None;
        self.fmu.look = Some(Job::spawn(move |_| {
            library()?;
            let text = config.to_text().map_err(said)?;
            Ok(sim_fmi::Model::for_export(entry, &text, lang, 2).map_err(said)?.variables)
        }));
    }

    /// The FMU's variables, or why there will be none; `None` while they are worked out.
    pub fn fmu_content(&self) -> Option<&Content> {
        self.fmu.content.as_ref()
    }

    pub fn fmu_running(&self) -> bool {
        self.fmu.job.is_some()
    }

    /// Writes the config as it is now to `path` as the dialog describes it, in the background, and closes the dialog. A job
    /// cancelled leaves no file.
    pub fn export_fmu(&mut self, path: &str, package: Package) {
        let form = self.inputs.fmu.take().unwrap_or_default();
        let (entry, config, written, lang) = (self.entry, self.config.clone(), self.config_text.clone(), self.lang);
        let path = path.to_string();
        self.fmu.job = Some(Job::spawn(move |_| {
            let binaries = vec![library()?];
            let text = config.to_text().map_err(said)?;
            let model = sim_fmi::Model::for_export(entry, &text, lang, if form.fmi3 { 3 } else { 2 }).map_err(said)?;
            check_cancelled();
            let bytes = match package {
                Package::Fmu => {
                    let by = sim_fmi::Signature { author: form.author, version: form.version, licence: form.licence };
                    model.signed(&by).archive(binaries)?
                }
                Package::Shell => {
                    let refused = |e: String| ("shell-error-file", format!("{}: {e}", form.shell));
                    let shell =
                        sim_core::files::read_to_string(Path::new(&form.shell)).map_err(|e| refused(e.to_string()))?;
                    let shell = sim_components::shell::Shell::parse(&shell).map_err(|e| refused(e.to_string()))?;
                    let model = model.signed(&sim_fmi::shell::signature(&shell));
                    let resolved = sim_components::catalog::resolve(entry, &config).map_err(said)?;
                    sim_fmi::shell::package(&shell, &model, binaries, (&config, &resolved, &written))?
                }
            };
            check_cancelled();
            match sim_core::files::write_atomic(Path::new(&path), bytes) {
                Ok(()) => Ok(("ui-fmu-written", path)),
                Err(e) => Err(("ui-fmu-failed", format!("{path}: {e}"))),
            }
        }));
    }
}
