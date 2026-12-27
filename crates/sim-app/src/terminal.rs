//! The terminal the app was started from, if it was. On Windows the app is a program with a window, which has no
//! terminal of its own and opens none; one it was started from is asked for (`attach`). What has to be said before there
//! is a window goes there, and without a terminal into a message box (`tell`).

use std::sync::atomic::{AtomicBool, Ordering::Relaxed};

/// Somebody can read what is printed.
static READ: AtomicBool = AtomicBool::new(false);
/// The window is up: it can say things itself.
static WINDOW: AtomicBool = AtomicBool::new(false);

/// What `--help` prints: a key per line, the option first.
const HELP: [(&str, &str); 20] = [
    ("--machine-file FILE", "help-machine-file"),
    ("--export-picture FILE", "help-export-picture"),
    ("--export-video FILE", "help-export-video"),
    ("--machine ID", "help-machine"),
    ("--size WIDTHxHEIGHT", "help-size"),
    ("--view YAW,PITCH", "help-view"),
    ("--at SECONDS", "help-at"),
    ("--no-marks", "help-no-marks"),
    ("--transparent", "help-transparent"),
    ("--depth-of-field", "help-depth-of-field"),
    ("--traced", "help-traced"),
    ("--seconds SECONDS", "help-seconds"),
    ("--speed FACTOR", "help-speed"),
    ("--fps NUMBER", "help-fps"),
    ("--samples NUMBER", "help-samples"),
    ("--set PATH=VALUE", "help-set"),
    ("--catalog DIR", "help-catalog"),
    ("--catalog-extra DIR", "help-catalog-extra"),
    ("--version", "help-version"),
    ("--help", "help-help"),
];

/// Takes the terminal the app was started from, if there is one. Called first of all.
pub fn attach() {
    READ.store(own::attach(), Relaxed);
}

#[cfg(windows)]
mod own {
    use std::os::windows::io::AsRawHandle;

    #[link(name = "kernel32")]
    unsafe extern "system" {
        fn AttachConsole(process: u32) -> i32;
        fn GetFileType(file: *mut std::ffi::c_void) -> u32;
        fn GetStdHandle(which: u32) -> *mut std::ffi::c_void;
        fn SetStdHandle(which: u32, file: *mut std::ffi::c_void) -> i32;
    }

    /// Output that goes to a file or into a pipe is read too, and stays there: the terminal taken would have it instead.
    pub fn attach() -> bool {
        // Standard input, output and errors.
        let own = [-10i32, -11, -12].map(|which| {
            // SAFETY: a number in, a handle out that is only asked what it is and put back while the program runs.
            let file = unsafe { GetStdHandle(which as u32) };
            // A file on a disk is 1, a pipe 3.
            (which as u32, file, matches!(unsafe { GetFileType(file) }, 1 | 3))
        });
        // SAFETY: a number in and one out; -1 is the process that started this one.
        let attached = unsafe { AttachConsole(u32::MAX) } != 0;
        for (which, file, _) in own.into_iter().filter(|(.., goes_on)| *goes_on) {
            // SAFETY: the handle was this program's a moment ago and nothing has closed it.
            unsafe { SetStdHandle(which, file) };
        }
        let out = std::io::stderr().as_raw_handle();
        // SAFETY: it only asks what the handle is; one that is none gives 0, FILE_TYPE_UNKNOWN.
        attached || (!out.is_null() && unsafe { GetFileType(out.cast()) } != 0)
    }
}

#[cfg(not(windows))]
mod own {
    /// Started from the desktop, the output goes to nobody or into the system's log.
    pub fn attach() -> bool {
        std::io::IsTerminal::is_terminal(&std::io::stderr())
    }
}

/// Says `text` before there is a window: on the terminal, and in a message box where there is none.
pub fn tell(title: &str, text: &str) {
    eprintln!("{text}");
    if !READ.load(Relaxed) {
        // On a thread of its own: this one may be the window's, and in the middle of a panic.
        let (title, text) = (title.to_string(), text.to_string());
        let dialog =
            rfd::MessageDialog::new().set_level(rfd::MessageLevel::Error).set_title(title).set_description(text);
        if cfg!(target_os = "macos") {
            // Only the main thread may show one there.
            dialog.show();
        } else {
            let _ = std::thread::spawn(move || dialog.show()).join();
        }
    }
}

/// The window is there from now on.
pub fn window_up() {
    WINDOW.store(true, Relaxed);
}

/// The app is still starting: a panic now is told by `tell`, as no window will.
pub fn starting() -> bool {
    !WINDOW.load(Relaxed)
}

pub fn help(tr: &sim_core::Translations) -> String {
    let mut out = format!("{}\n\nsim-app [OPTIONS]\n\n", tr.tr("ui-window-title"));
    for (option, key) in HELP {
        out += &format!("  {option:24}{}\n", tr.tr(key));
    }
    out + "\n" + tr.tr("help-more")
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every option `main` reads is in the help, in both languages.
    #[test]
    fn the_help_names_every_option() {
        let main = include_str!("main.rs");
        for lang in ["en", "de"] {
            let tr = crate::model::texts(lang, sim_machines::MACHINES[0]);
            let help = help(&tr);
            for (option, key) in HELP {
                let name = option.split(' ').next().unwrap();
                assert!(main.contains(&format!("\"{name}\"")), "{name} is not read");
                assert!(help.contains(option) && tr.tr(key) != key, "{lang} {key}");
            }
            for read in main.split("\"--").skip(1).filter_map(|rest| rest.split('"').next()) {
                assert!(help.contains(&format!("--{read}")), "--{read} is not in the help");
            }
        }
    }
}
