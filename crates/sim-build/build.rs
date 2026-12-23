//! Asks git for the commit and for changes since. Without git, or outside a repository, the build says neither.

use std::process::Command;

fn git(args: &[&str]) -> Option<String> {
    let out = Command::new("git").args(args).current_dir("../..").output().ok()?;
    out.status.success().then(|| String::from_utf8_lossy(&out.stdout).trim().to_string())
}

fn main() {
    println!("cargo::rerun-if-changed=build.rs");
    // A source archive unpacked inside somebody else's repository has that one's commits, not its own.
    let own = git(&["ls-files", "--error-unmatch", "crates/sim-build/build.rs"]).is_some();
    let Some(commit) = git(&["rev-parse", "HEAD"]).filter(|_| own) else { return };
    // What goes into the programs, and the log of HEAD, which a commit and a checkout write to. Not git's index: any
    // `git status` touches that.
    for path in ["crates", "catalog", "machines", "Cargo.toml", "Cargo.lock"] {
        println!("cargo::rerun-if-changed=../../{path}");
    }
    if let Some(log) = git(&["rev-parse", "--path-format=absolute", "--git-path", "logs/HEAD"]) {
        println!("cargo::rerun-if-changed={log}");
    }
    println!("cargo::rustc-env=SIM_BUILD_COMMIT={commit}");
    let changed = git(&["status", "--porcelain", "--", "crates", "catalog", "machines", "Cargo.toml", "Cargo.lock"]);
    if changed.is_none_or(|files| !files.is_empty()) {
        println!("cargo::rustc-env=SIM_BUILD_MODIFIED=1");
    }
}
