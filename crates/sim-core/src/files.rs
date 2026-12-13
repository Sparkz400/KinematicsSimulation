//! Writing a file the user may already have: a failure must never leave it truncated. The front ends (the app, the
//! command line) write every user file through here.

use std::io::Write;
use std::path::{Path, PathBuf};

/// A new, empty file beside `path` (in the same folder, so that a rename moves it over `path`), its name ending in
/// `path`'s, so that its extension is `path`'s. The name is not secret: it is created only where nothing is, so that a
/// file or link already at it (one planted to make the write go elsewhere) is never opened, and the next name is tried.
pub fn create_beside(path: &Path) -> std::io::Result<(PathBuf, std::fs::File)> {
    let path = &target_of(path);
    let name = path.file_name().ok_or_else(|| std::io::Error::other("no file name"))?;
    for n in 0..100 {
        let mut temp_name = std::ffi::OsString::from(format!(".{}-{n}-", std::process::id()));
        temp_name.push(name);
        let temp = path.with_file_name(temp_name);
        match std::fs::OpenOptions::new().write(true).create_new(true).open(&temp) {
            Ok(file) => return Ok((temp, file)),
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {}
            Err(e) => return Err(e),
        }
    }
    Err(std::io::Error::new(std::io::ErrorKind::AlreadyExists, "no free temporary name beside the file"))
}

/// The file `path` stands for: where a link points, so that a write replaces the file and not the link; `path` itself
/// where nothing is yet.
fn target_of(path: &Path) -> PathBuf {
    std::fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf())
}

/// The temporary file renamed over `path` when `done` is Ok (with the permissions of the file it replaces), removed when
/// anything failed.
pub fn finish(temp: &Path, path: &Path, done: std::io::Result<()>) -> std::io::Result<()> {
    let path = &target_of(path);
    let done = done.and_then(|()| {
        if let Ok(old) = std::fs::metadata(path) {
            std::fs::set_permissions(temp, old.permissions())?;
        }
        std::fs::rename(temp, path)
    });
    if done.is_err() {
        let _ = std::fs::remove_file(temp);
    }
    done
}

/// Runs `write` on a new file beside `path` (`create_beside`) and renames it over `path` when that succeeded, so that
/// `path` is either the old file or the whole new one. For a writer that opens the file by its name (an image's
/// encoder): it opens the file made here, which no one else could have put there.
pub fn write_atomic_via(path: &Path, write: impl FnOnce(&Path) -> std::io::Result<()>) -> std::io::Result<()> {
    let (temp, file) = create_beside(path)?;
    drop(file);
    let done = write(&temp);
    finish(&temp, path, done)
}

/// `write_atomic_via` for a writer that takes the open file.
pub fn write_atomic_with(
    path: &Path,
    write: impl FnOnce(&mut std::fs::File) -> std::io::Result<()>,
) -> std::io::Result<()> {
    let (temp, mut file) = create_beside(path)?;
    let done = write(&mut file).and_then(|()| file.flush()).and_then(|()| file.sync_all());
    drop(file);
    finish(&temp, path, done)
}

/// `bytes` as the whole content of `path`, by `write_atomic_with`.
pub fn write_atomic(path: &Path, bytes: impl AsRef<[u8]>) -> std::io::Result<()> {
    write_atomic_with(path, |file| file.write_all(bytes.as_ref()))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn folder(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("sim-core-files-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    /// A write that fails half way, and a rename that cannot happen (the target is a folder), leave the old file
    /// (or folder) as it was and no temporary file behind. A second write replaces the first (on Windows too).
    #[test]
    fn a_failed_write_leaves_the_old_file_and_no_temp() {
        let dir = folder("failed");
        let file = dir.join("a.toml");
        write_atomic(&file, "old").unwrap();
        write_atomic(&file, "new").unwrap();
        assert_eq!(std::fs::read_to_string(&file).unwrap(), "new");
        let failed = write_atomic_with(&file, |f| {
            f.write_all(b"half")?;
            Err(std::io::Error::other("disk full"))
        });
        assert!(failed.is_err());
        assert_eq!(std::fs::read_to_string(&file).unwrap(), "new");
        assert!(write_atomic_via(&file, |_| Err(std::io::Error::other("encoder failed"))).is_err());
        // The rename fails: a folder is in the way.
        let folder = dir.join("b.toml");
        std::fs::create_dir(&folder).unwrap();
        assert!(write_atomic(&folder, "x").is_err() && folder.is_dir());
        assert!(write_atomic(&dir.join("missing").join("c.toml"), "x").is_err());
        let left: Vec<_> = std::fs::read_dir(&dir).unwrap().map(|e| e.unwrap().file_name()).collect();
        assert_eq!(left.len(), 2, "only a.toml and b.toml: {left:?}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A file already at the temporary name (planted there, or a link to another file) is neither written nor
    /// moved over the target: the write takes the next name. A plain file stands in for a link, which opened would
    /// send the write to a file of the planter's choosing, and works on every system.
    #[test]
    fn a_file_at_the_temporary_name_is_left_alone() {
        let dir = folder("planted");
        let file = dir.join("a.toml");
        let planted = dir.join(format!(".{}-0-a.toml", std::process::id()));
        std::fs::write(&planted, "planted").unwrap();
        write_atomic(&file, "new").unwrap();
        assert_eq!(std::fs::read_to_string(&planted).unwrap(), "planted");
        assert_eq!(std::fs::read_to_string(&file).unwrap(), "new");
        write_atomic_via(&file, |temp| std::fs::write(temp, "via")).unwrap();
        assert_eq!(std::fs::read_to_string(&planted).unwrap(), "planted");
        assert_eq!(std::fs::read_to_string(&file).unwrap(), "via");
        let (temp, _) = create_beside(&file).unwrap();
        assert_ne!(temp, planted);
        assert!(temp.to_string_lossy().ends_with("a.toml"), "{}", temp.display());
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A write through a symbolic link updates the file it points to and leaves the link a link (skipped where the
    /// system lets only a privileged user make one, as Windows does).
    #[cfg(any(unix, windows))]
    #[test]
    fn a_write_through_a_link_keeps_the_link() {
        let dir = folder("link");
        let target = dir.join("real.toml");
        let link = dir.join("link.toml");
        std::fs::write(&target, "old").unwrap();
        #[cfg(unix)]
        let made = std::os::unix::fs::symlink(&target, &link);
        #[cfg(windows)]
        let made = std::os::windows::fs::symlink_file(&target, &link);
        if made.is_err() {
            eprintln!("no symbolic links here: skipped");
            return;
        }
        write_atomic(&link, "new").unwrap();
        assert!(std::fs::symlink_metadata(&link).unwrap().file_type().is_symlink(), "the link was replaced");
        assert_eq!(std::fs::read_to_string(&target).unwrap(), "new");
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The new file has the permissions of the one it replaces.
    #[cfg(unix)]
    #[test]
    fn a_write_keeps_the_permissions() {
        use std::os::unix::fs::PermissionsExt;
        let dir = folder("mode");
        let file = dir.join("a.toml");
        std::fs::write(&file, "old").unwrap();
        std::fs::set_permissions(&file, std::fs::Permissions::from_mode(0o640)).unwrap();
        write_atomic(&file, "new").unwrap();
        assert_eq!(std::fs::metadata(&file).unwrap().permissions().mode() & 0o777, 0o640);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
