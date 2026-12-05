//! Writing a file the user may already have: a failure must never leave it truncated.

use std::io::Write;
use std::path::Path;

/// Runs `write` on a new file beside `path` (named so that its extension is `path`'s) and renames it over `path` when
/// that succeeded, so that `path` is either the old file or the whole new one. The new file is removed again when
/// anything fails.
pub fn write_atomic_via(path: &Path, write: impl FnOnce(&Path) -> std::io::Result<()>) -> std::io::Result<()> {
    let name = path.file_name().ok_or_else(|| std::io::Error::other("no file name"))?;
    let mut temp_name = std::ffi::OsString::from(format!(".{}-", std::process::id()));
    temp_name.push(name);
    let temp = path.with_file_name(temp_name);
    let done = write(&temp).and_then(|()| std::fs::rename(&temp, path));
    if done.is_err() {
        let _ = std::fs::remove_file(&temp);
    }
    done
}

/// `write_atomic_via` for a writer that takes the open file.
pub fn write_atomic_with(
    path: &Path,
    write: impl FnOnce(&mut std::fs::File) -> std::io::Result<()>,
) -> std::io::Result<()> {
    write_atomic_via(path, |temp| {
        let mut file = std::fs::File::create(temp)?;
        write(&mut file)?;
        file.flush()?;
        file.sync_all()
    })
}

/// `bytes` as the whole content of `path`, by `write_atomic_with`.
pub fn write_atomic(path: &Path, bytes: impl AsRef<[u8]>) -> std::io::Result<()> {
    write_atomic_with(path, |file| file.write_all(bytes.as_ref()))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A write that fails half way, and a rename that cannot happen (the target is a folder), leave the old file
    /// (or folder) as it was and no temporary file behind.
    #[test]
    fn a_failed_write_leaves_the_old_file_and_no_temp() {
        let dir = std::env::temp_dir().join(format!("sim-app-files-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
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
        // The rename fails: a folder is in the way.
        let folder = dir.join("b.toml");
        std::fs::create_dir(&folder).unwrap();
        assert!(write_atomic(&folder, "x").is_err() && folder.is_dir());
        assert!(write_atomic(&dir.join("missing").join("c.toml"), "x").is_err());
        let left: Vec<_> = std::fs::read_dir(&dir).unwrap().map(|e| e.unwrap().file_name()).collect();
        assert_eq!(left.len(), 2, "only a.toml and b.toml: {left:?}");
        let _ = std::fs::remove_dir_all(&dir);
    }
}
