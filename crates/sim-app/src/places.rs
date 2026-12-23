//! Where the app writes what the user did not name a place for: recordings into the user's videos, exports and reports
//! into the documents, or all of it into one folder the user picks (kept in the settings). Never the working folder,
//! which for an installed app is the program's own, where a user may not write.

use crate::model::Message;
use std::path::{Path, PathBuf};

/// The app's folder inside the user's.
const APP: &str = "KinematicsSimulation";

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Kind {
    Videos,
    Documents,
}

/// The folder for `kind`: the one the user picked (`chosen`), else the app's in the system's folder of that kind; `None`
/// where the system names none.
pub fn folder(chosen: Option<&str>, kind: Kind) -> Option<PathBuf> {
    match chosen.map(str::trim).filter(|c| !c.is_empty()) {
        Some(chosen) => std::path::absolute(chosen).ok(),
        None => known(kind, |name| std::env::var(name).ok()).map(|folder| folder.join(APP)),
    }
}

/// `folder`, made where it was not there and tried by writing into it: what cannot be written is said before a recording
/// or an export is lost.
pub fn ready(chosen: Option<&str>, kind: Kind) -> Result<PathBuf, Message> {
    let folder = folder(chosen, kind).ok_or(("ui-folder-none", String::new()))?;
    let tried = std::fs::create_dir_all(&folder).and_then(|()| {
        let (file, open) = sim_core::files::create_beside(&folder.join("try"))?;
        drop(open);
        std::fs::remove_file(file)
    });
    tried.map(|()| folder.clone()).map_err(|e| ("ui-folder-refused", format!("{}: {e}", folder.display())))
}

/// Shows `folder` in the system's file manager.
pub fn show(folder: &Path) -> Result<(), Message> {
    let program = if cfg!(windows) {
        "explorer"
    } else if cfg!(target_os = "macos") {
        "open"
    } else {
        "xdg-open"
    };
    let started = std::process::Command::new(program).arg(folder).spawn();
    started.map(drop).map_err(|e| ("ui-folder-not-shown", format!("{}: {e}", folder.display())))
}

/// Goes to the user's folder where the app was started in its own (the installed shortcut), in the system's or at the
/// root of the disk: a file name typed without a folder then means the user's documents.
pub fn leave_program(chosen: Option<&str>) {
    let (Ok(at), Ok(program)) = (std::env::current_dir(), std::env::current_exe()) else { return };
    let system = std::env::var_os("SystemRoot").map(PathBuf::from);
    if is_programs(&at, &program, system.as_deref())
        && let Ok(folder) = ready(chosen, Kind::Documents)
    {
        // Where it cannot be gone to, everything stays as it was.
        let _ = std::env::set_current_dir(folder);
    }
}

/// Whether `at` is no folder of the user's: in the folder `program` was installed to, in `system`, or a disk's root.
fn is_programs(at: &Path, program: &Path, system: Option<&Path>) -> bool {
    let own = program.parent().map(|dir| if dir.ends_with("bin") { dir.parent().unwrap_or(dir) } else { dir });
    at.parent().is_none() || [own, system].into_iter().flatten().any(|folder| at.starts_with(folder))
}

#[cfg(windows)]
fn known(kind: Kind, _: impl Fn(&str) -> Option<String>) -> Option<PathBuf> {
    use std::ffi::{OsString, c_void};
    use std::os::windows::ffi::OsStringExt;
    #[repr(C)]
    struct Guid(u32, u16, u16, [u8; 8]);
    #[link(name = "shell32")]
    unsafe extern "system" {
        fn SHGetKnownFolderPath(id: *const Guid, flags: u32, user: *mut c_void, path: *mut *mut u16) -> i32;
    }
    #[link(name = "ole32")]
    unsafe extern "system" {
        fn CoTaskMemFree(memory: *mut c_void);
    }
    let id = match kind {
        // FOLDERID_Videos and FOLDERID_Documents (KnownFolders.h).
        Kind::Videos => Guid(0x18989B1D, 0x99B5, 0x455B, [0x84, 0x1C, 0xAB, 0x7C, 0x74, 0xE4, 0xDD, 0xFC]),
        Kind::Documents => Guid(0xFDD39AD0, 0x238F, 0x46AF, [0xAD, 0xB4, 0x6C, 0x85, 0x48, 0x03, 0x69, 0xC7]),
    };
    let mut path = std::ptr::null_mut();
    // SAFETY: `id` lives through the call and `path` takes one pointer; where the call succeeds it is a text ending in
    // 0, read up to there. The memory is the caller's to free in either case, once.
    unsafe {
        let found = SHGetKnownFolderPath(&id, 0, std::ptr::null_mut(), &mut path) == 0 && !path.is_null();
        let folder = found.then(|| {
            let length = (0..).take_while(|i| *path.add(*i) != 0).count();
            PathBuf::from(OsString::from_wide(std::slice::from_raw_parts(path, length)))
        });
        CoTaskMemFree(path.cast());
        folder
    }
}

/// `~/Movies` and `~/Documents` on macOS; elsewhere what the desktop's `user-dirs.dirs` says, else `~/Videos` and
/// `~/Documents`.
#[cfg(not(windows))]
fn known(kind: Kind, env: impl Fn(&str) -> Option<String>) -> Option<PathBuf> {
    let home = env("HOME").filter(|h| !h.is_empty()).map(PathBuf::from)?;
    if cfg!(target_os = "macos") {
        return Some(home.join(if kind == Kind::Videos { "Movies" } else { "Documents" }));
    }
    let config = env("XDG_CONFIG_HOME").filter(|c| !c.is_empty()).map_or_else(|| home.join(".config"), PathBuf::from);
    let named = std::fs::read_to_string(config.join("user-dirs.dirs")).ok();
    named
        .and_then(|text| {
            user_dir(&text, if kind == Kind::Videos { "XDG_VIDEOS_DIR" } else { "XDG_DOCUMENTS_DIR" }, &home)
        })
        .or_else(|| Some(home.join(if kind == Kind::Videos { "Videos" } else { "Documents" })))
}

/// The folder `key` has in a `user-dirs.dirs`: `XDG_VIDEOS_DIR="$HOME/Videos"`. The home folder itself stands for none.
#[cfg_attr(windows, allow(dead_code))]
fn user_dir(text: &str, key: &str, home: &Path) -> Option<PathBuf> {
    let value = text.lines().find_map(|line| line.trim().strip_prefix(key)?.trim_start().strip_prefix('='))?;
    let value = value.trim().trim_matches('"');
    let folder = match value.strip_prefix("$HOME") {
        Some(rest) => home.join(rest.trim_start_matches('/')),
        None => PathBuf::from(value),
    };
    (folder.has_root() && folder != home).then_some(folder)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The system names both folders, and they are the user's: not the working folder's.
    #[test]
    fn the_system_names_the_folders() {
        let at = std::env::current_dir().unwrap();
        for kind in [Kind::Videos, Kind::Documents] {
            let Some(found) = folder(None, kind) else {
                assert!(std::env::var_os("HOME").is_none() && !cfg!(windows), "a user has a folder");
                continue;
            };
            assert!(found.is_absolute() && found.ends_with(APP) && !found.starts_with(&at), "{}", found.display());
        }
        assert_ne!(folder(None, Kind::Videos), folder(None, Kind::Documents));
    }

    /// The picked folder is made when it is needed and stays empty; one that cannot be is refused by its name.
    #[test]
    fn a_picked_folder_is_made_or_refused() {
        let dir = std::env::temp_dir().join(format!("sim-app-places-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let new = dir.join("a").join("b");
        let picked = new.to_str().unwrap();
        assert_eq!(ready(Some(picked), Kind::Videos), Ok(new.clone()));
        assert_eq!(std::fs::read_dir(&new).unwrap().count(), 0, "nothing is left of the try");
        let file = dir.join("file");
        std::fs::write(&file, "x").unwrap();
        let below = file.join("below");
        let refused = ready(Some(below.to_str().unwrap()), Kind::Documents).unwrap_err();
        assert!(refused.0 == "ui-folder-refused" && refused.1.contains("below"), "{refused:?}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn the_programs_folder_is_left_and_the_users_is_not() {
        let root = std::path::absolute("/").unwrap();
        let of = |parts: &[&str]| parts.iter().fold(root.clone(), |at, part| at.join(part));
        let installed = of(&["apps", "Kinematics Simulation", "bin", "sim-app"]);
        let system = of(&["system"]);
        let programs = |at: &Path, program: &Path| is_programs(at, program, Some(&system));
        assert!(programs(&of(&["apps", "Kinematics Simulation"]), &installed));
        assert!(programs(&of(&["apps", "Kinematics Simulation", "bin"]), &installed));
        assert!(programs(&of(&["system", "32"]), &installed) && programs(&root, &installed));
        assert!(!programs(&of(&["home", "work"]), &installed));
        // Built from the sources and started in them.
        assert!(!programs(&of(&["src"]), &of(&["src", "target", "debug", "sim-app"])));
    }

    #[test]
    fn the_desktops_folders_are_read() {
        let home = Path::new("/home/a");
        let text = "# made by xdg\nXDG_VIDEOS_DIR=\"$HOME/Filme\"\nXDG_DOCUMENTS_DIR=\"/data/docs\"\nXDG_MUSIC_DIR=\"$HOME/\"\n";
        assert_eq!(user_dir(text, "XDG_VIDEOS_DIR", home), Some(home.join("Filme")));
        assert_eq!(user_dir(text, "XDG_DOCUMENTS_DIR", home), Some(PathBuf::from("/data/docs")));
        assert_eq!(user_dir(text, "XDG_MUSIC_DIR", home), None, "the home folder stands for none");
        assert_eq!(user_dir(text, "XDG_PICTURES_DIR", home), None);
    }
}
