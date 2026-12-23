//! The window and the desktop around it: where its file dialogs start and what it writes goes, the drafts and crash logs
//! beside the settings (`sim_app::draft`, `sim_app::crash`), and text pasted from another program.

use crate::State;
use bevy::prelude::*;
use bevy_egui::egui;
use sim_app::draft::{self, Draft, Keeper};
use sim_app::model::Message;
use sim_app::places::{self, Kind};
use sim_app::{crash, terminal};
use std::path::{Path, PathBuf};
use std::sync::{Mutex, PoisonError};

/// What the window keeps of it.
pub struct Desk {
    /// The folder the user picked for what the app writes; `None` for the system's own (`places::folder`).
    pub folder: Option<String>,
    /// The drafts of runs that did not end properly, newest first: offered one at a time.
    pub left: Vec<Draft>,
    keeper: Option<Keeper>,
    /// The folder with the drafts and the logs.
    own: Option<PathBuf>,
}

impl Default for Desk {
    fn default() -> Self {
        // A test must not write into the user's folders.
        let tests = || std::env::temp_dir().join(format!("sim-app-desk-{}", std::process::id()));
        Self { folder: cfg!(test).then(|| tests().display().to_string()), left: Vec::new(), keeper: None, own: None }
    }
}

/// What the user does with the folders (the settings window, a message beside its file).
#[derive(Debug, Clone, PartialEq)]
pub enum FolderAction {
    Pick,
    /// The system's own folders again.
    Reset,
    /// Shows the folder recordings go to.
    Videos,
    /// The one the dialogs start in.
    Documents,
    /// The one with the drafts and logs.
    Own,
    /// The one a file lies in.
    Of(String),
}

/// What the user answers to a draft offered.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum DraftAnswer {
    Restore,
    Drop,
    /// Not now: it is offered again at the next start.
    Later,
}

/// Where the file dialogs start: where the last one ended, at first the folder for documents.
static AT: Mutex<Option<PathBuf>> = Mutex::new(None);

/// The system's file dialog, starting where the last one ended.
pub fn dialog() -> rfd::FileDialog {
    let at = AT.lock().unwrap_or_else(PoisonError::into_inner).clone();
    let dialog = rfd::FileDialog::new();
    // Made only now: whoever never saves gets no empty folder.
    match at.filter(|folder| std::fs::create_dir_all(folder).is_ok()) {
        Some(folder) => dialog.set_directory(folder),
        None => dialog,
    }
}

/// What a dialog gave back; the next one starts there.
pub fn picked(path: Option<PathBuf>) -> Option<PathBuf> {
    if let Some(folder) = path.as_deref().and_then(Path::parent) {
        *AT.lock().unwrap_or_else(PoisonError::into_inner) = Some(folder.to_path_buf());
    }
    path
}

impl Desk {
    pub fn set_folder(&mut self, folder: Option<String>) {
        self.folder = folder;
        *AT.lock().unwrap_or_else(PoisonError::into_inner) = places::folder(self.folder.as_deref(), Kind::Documents);
    }

    /// Keeps this run's work in `own` from now on, and looks for what other runs left there.
    pub fn start(&mut self, own: &Path) -> Vec<Message> {
        self.own = Some(own.to_path_buf());
        let mut said: Vec<Message> =
            crash::left(&logs(own)).into_iter().map(|log| ("ui-crash-left", log.display().to_string())).collect();
        match Keeper::start(&own.join("autosave")) {
            Ok(keeper) => {
                for file in keeper.left() {
                    match Draft::read(&file) {
                        Some(draft) => self.left.push(draft),
                        None => said.push(("ui-draft-unreadable", file.display().to_string())),
                    }
                }
                self.keeper = Some(keeper);
            }
            Err(e) => said.push(("ui-draft-refused", format!("{}: {e}", own.display()))),
        }
        said
    }

    /// What a folder button does; what it has to say.
    pub fn folders(&mut self, what: FolderAction) -> Result<(), Message> {
        let at = |kind| places::ready(self.folder.as_deref(), kind);
        let shown = match what {
            FolderAction::Pick => {
                if let Some(folder) = dialog().pick_folder() {
                    let folder = folder.display().to_string();
                    places::ready(Some(&folder), Kind::Documents)?;
                    self.set_folder(Some(folder));
                }
                return Ok(());
            }
            FolderAction::Reset => {
                self.set_folder(None);
                return Ok(());
            }
            FolderAction::Videos => at(Kind::Videos)?,
            FolderAction::Documents => at(Kind::Documents)?,
            FolderAction::Own => self.own.clone().ok_or(("ui-folder-none", String::new()))?,
            FolderAction::Of(file) => std::path::absolute(&file)
                .ok()
                .map(|file| if file.is_dir() { file } else { file.parent().map_or(file.clone(), Path::to_path_buf) })
                .ok_or(("ui-folder-none", file))?,
        };
        places::show(&shown)
    }
}

/// The app with its version, what it was built from and the system: what a crash log and `--version` name.
pub fn version() -> String {
    let modified = if sim_build::MODIFIED { "+" } else { "" };
    let (number, commit) = (env!("CARGO_PKG_VERSION"), sim_build::COMMIT.unwrap_or("-"));
    format!("sim-app {number} ({commit}{modified}) {} {}", std::env::consts::OS, std::env::consts::ARCH)
}

pub fn logs(own: &Path) -> PathBuf {
    own.join("logs")
}

/// The draft offered is answered.
pub fn answer(state: &mut State, answer: DraftAnswer) {
    if state.desk.left.is_empty() {
        return;
    }
    let draft = state.desk.left.remove(0);
    match answer {
        DraftAnswer::Restore => {
            state.model.open_draft(draft);
            crate::show_opened(state);
            // One would take the place of the other: the rest is offered at the next start.
            state.desk.left.clear();
        }
        DraftAnswer::Drop => draft::drop_left(&draft.at),
        DraftAnswer::Later => state.desk.left.clear(),
    }
}

/// Every frame: the work is kept, and a job's crash is told. At a proper end nothing is left; ended from outside
/// (Ctrl+C in the terminal) nobody was asked about the edits, and their draft stays.
pub fn keep(mut state: ResMut<State>, mut exits: MessageReader<AppExit>) {
    let state = &mut *state;
    terminal::window_up();
    crash::machine(state.model.entry.id);
    for log in crash::news() {
        state.model.messages.push(("ui-crash-job", log.display().to_string()));
    }
    let Some(keeper) = &mut state.desk.keeper else { return };
    if exits.read().last().is_some_and(AppExit::is_success) {
        keeper.end(state.model.own());
        state.desk.keeper = None;
    } else if let Some(message) = keeper.watch(&state.model) {
        state.model.messages.push(message);
    }
}

/// Text pasted comes from bevy_egui as if it were typed, and typed text keeps what a field of one line cannot hold: a
/// cell copied in Excel ends with a line break. As pasted text egui takes such characters out.
pub fn paste(mut inputs: Query<&mut bevy_egui::EguiInput>) {
    for mut input in &mut inputs {
        for event in &mut input.events {
            if let egui::Event::Text(text) = event
                && text.contains(char::is_control)
            {
                let text = text.trim_end_matches(['\r', '\n']).replace("\r\n", "\n");
                *event = egui::Event::Paste(text);
            }
        }
    }
}
