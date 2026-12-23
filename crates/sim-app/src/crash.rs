//! What is left of a crash: a text file per panic, of the window or of a job behind it, in the app's own folder, and a
//! word about it, at once where the app goes on and at the next start where it did not. It names the version, the
//! system, the machine and what was done last, not what was typed or which files were open.

use std::collections::VecDeque;
use std::path::{Path, PathBuf};
use std::sync::{Mutex, PoisonError};

/// The last actions a log names, the logs one run writes at most (a job that fails again and again), and those kept.
const ACTIONS: usize = 30;
const PER_RUN: usize = 5;
const KEPT: usize = 20;

/// A log nobody was told about yet ends so.
const NEW: &str = ".new.txt";

struct Noted {
    version: String,
    machine: String,
    actions: VecDeque<String>,
    written: usize,
    untold: Vec<PathBuf>,
}

static NOTED: Mutex<Noted> = Mutex::new(Noted {
    version: String::new(),
    machine: String::new(),
    actions: VecDeque::new(),
    written: 0,
    untold: Vec::new(),
});

fn noted<T>(work: impl FnOnce(&mut Noted) -> T) -> T {
    work(&mut NOTED.lock().unwrap_or_else(PoisonError::into_inner))
}

/// From now on every panic, on any thread, leaves a log in `folder`; it is still said on the terminal. One on the main
/// thread ends the app: `end` says so there and then, with the log's name and what the panic said.
pub fn watch(folder: PathBuf, version: String, end: impl Fn(&str, &str) + Send + Sync + 'static) {
    noted(|n| n.version = version);
    let before = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        before(info);
        let log = write(&folder, &what(info)).map_or(String::new(), |log| log.display().to_string());
        if std::thread::current().name() == Some("main") {
            end(&log, info.payload_as_str().unwrap_or_default());
        }
    }));
}

fn what(info: &std::panic::PanicHookInfo) -> String {
    let thread = std::thread::current();
    let at = info.location().map_or(String::new(), |l| format!(" at {}:{}", l.file(), l.line()));
    let said = info.payload_as_str().unwrap_or("(no message)");
    let trace = std::backtrace::Backtrace::force_capture();
    format!("thread \"{}\"{at}:\n{said}\n\n{trace}", thread.name().unwrap_or("job"))
}

/// Writes the log of `what`. Nothing here may fail loudly: a panic in a panic ends the app without a word.
fn write(folder: &Path, what: &str) -> Option<PathBuf> {
    // `try_lock`: the panic may have come while this was held.
    let mut noted = match NOTED.try_lock() {
        Ok(noted) => Some(noted),
        Err(std::sync::TryLockError::Poisoned(noted)) => Some(noted.into_inner()),
        Err(std::sync::TryLockError::WouldBlock) => None,
    };
    let n = noted.as_ref().map_or(0, |n| n.written);
    if n >= PER_RUN || std::fs::create_dir_all(folder).is_err() {
        return None;
    }
    let mut text = String::new();
    if let Some(noted) = &noted {
        text += &format!("{}\nmachine: {}\nlast actions, newest last:\n", noted.version, noted.machine);
        noted.actions.iter().for_each(|a| text += &format!("  {a}\n"));
    }
    text += &format!("\n{what}\n");
    let file = folder.join(format!("crash-{}-{}-{n}{NEW}", crate::video::now_stamp(), std::process::id()));
    std::fs::write(&file, without_home(&text)).ok()?;
    if let Some(noted) = &mut noted {
        noted.written += 1;
        noted.untold.push(file.clone());
    }
    Some(file)
}

/// `text` with the user's folder as `~`: its name is mostly the user's.
fn without_home(text: &str) -> String {
    let homes = ["USERPROFILE", "HOME"].into_iter().filter_map(|name| std::env::var(name).ok());
    homes
        .filter(|home| home.len() > 3)
        .fold(text.to_string(), |text, home| text.replace(&home, "~").replace(&home.replace('\\', "/"), "~"))
}

/// Remembers what was done, by the first word of its debug text: what it was, not with which file or value.
pub fn note(action: &impl std::fmt::Debug) {
    struct Name(String);
    impl std::fmt::Write for Name {
        fn write_str(&mut self, part: &str) -> std::fmt::Result {
            let word = part.find(|c: char| !c.is_alphanumeric() && c != '_').unwrap_or(part.len());
            self.0.push_str(&part[..word]);
            // The rest (a plot's points, all inputs) is not even written out.
            if word < part.len() { Err(std::fmt::Error) } else { Ok(()) }
        }
    }
    let mut name = Name(String::new());
    let _ = std::fmt::write(&mut name, format_args!("{action:?}"));
    noted(|n| {
        // A drag is one action.
        if n.actions.back() != Some(&name.0) {
            n.actions.push_back(name.0);
            if n.actions.len() > ACTIONS {
                n.actions.pop_front();
            }
        }
    });
}

pub fn machine(id: &str) {
    noted(|n| {
        if n.machine != id {
            n.machine = id.to_string();
        }
    });
}

/// The logs written since this was last asked, now told: their files as they are called from then on.
pub fn news() -> Vec<PathBuf> {
    let untold = noted(|n| std::mem::take(&mut n.untold));
    untold.into_iter().map(told).collect()
}

/// The logs of runs that ended before they could tell, oldest first; the oldest of all are removed past `KEPT`.
pub fn left(folder: &Path) -> Vec<PathBuf> {
    let Ok(files) = std::fs::read_dir(folder) else { return Vec::new() };
    let log = |path: &PathBuf| path.file_name().and_then(|n| n.to_str()).is_some_and(|n| n.starts_with("crash-"));
    let mut logs: Vec<PathBuf> = files.flatten().map(|f| f.path()).filter(log).collect();
    // Their names begin with the time.
    logs.sort();
    let old = logs.len().saturating_sub(KEPT);
    logs.drain(..old).for_each(|log| drop(std::fs::remove_file(log)));
    logs.into_iter().filter(|log| log.to_string_lossy().ends_with(NEW)).map(told).collect()
}

fn told(log: PathBuf) -> PathBuf {
    let name = log.to_string_lossy().trim_end_matches(NEW).to_string() + ".txt";
    if std::fs::rename(&log, &name).is_ok() { name.into() } else { log }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Debug)]
    #[allow(dead_code)]
    enum Did {
        Open(String),
        Save { file: String },
        Undo,
    }

    /// A panic in a job leaves a log that names what was done and where, without what was typed; it is told once, now or
    /// at the next start. All in one test: the hook is the process's.
    #[test]
    fn a_panic_leaves_a_log_that_is_told_once() {
        let folder = std::env::temp_dir().join(format!("sim-app-crash-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&folder);
        watch(folder.clone(), "app 1.2.3 (abc) on test".into(), |_, _| {});
        machine("some-machine");
        note(&Did::Open("secret.toml".into()));
        note(&Did::Save { file: "secret.toml".into() });
        note(&Did::Undo);
        note(&Did::Undo);
        let home = std::env::var("USERPROFILE").or_else(|_| std::env::var("HOME")).unwrap_or_else(|_| "none".into());
        let job = crate::model::Job::<()>::spawn(move |_| panic!("the job's own words, {home}/x"));
        assert_eq!(job.wait(std::time::Duration::from_secs(60)), Some(Err(("ui-job-ended", String::new()))));
        let logs = news();
        assert_eq!((logs.len(), news().len(), left(&folder).len()), (1, 0, 0), "{logs:?}");
        let text = std::fs::read_to_string(&logs[0]).unwrap();
        for part in
            ["app 1.2.3 (abc) on test", "some-machine", "  Open\n  Save\n  Undo\n\n", "the job's own words, ~/x"]
        {
            assert!(text.contains(part), "{part} is not in:\n{text}");
        }
        assert!(text.contains("crash.rs:") && !text.contains("secret"), "{text}");
        // The app died before it could tell: the next start does, once.
        write(&folder, "again");
        noted(|n| n.untold.clear());
        assert_eq!((left(&folder).len(), left(&folder).len()), (1, 0));
        for _ in 0..PER_RUN + 3 {
            write(&folder, "again and again");
        }
        assert_eq!(std::fs::read_dir(&folder).unwrap().count(), PER_RUN);
        let _ = std::fs::remove_dir_all(&folder);
    }
}
