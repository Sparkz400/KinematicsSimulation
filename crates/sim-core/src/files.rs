//! Writing a file the user may already have: a failure must never leave it truncated. The front ends (the app, the
//! command line) write every user file through here.
//!
//! And the one place that says which files may be opened at all (`place`): what a config, task, line or project file
//! names, and what a command is given, is read and written through here, so that a process that runs someone else's
//! files (`confine`) opens nothing outside its folder, whichever way the name came in.

use std::io::{Error, ErrorKind, Read, Result, Write};
use std::path::{Component, Path, PathBuf};
use std::sync::OnceLock;

/// The folder this process stays in and the working folder that relative names start from, both with links resolved.
static CONFINED: OnceLock<(PathBuf, PathBuf)> = OnceLock::new();

/// From now on this process opens files below `root` only, which the working folder has to be in. It cannot be undone.
pub fn confine(root: &Path) -> Result<()> {
    let root = std::fs::canonicalize(root)?;
    let from = std::fs::canonicalize(std::env::current_dir()?)?;
    if !from.starts_with(&root) {
        return Err(outside());
    }
    CONFINED.get_or_init(|| (root, from));
    Ok(())
}

fn outside() -> Error {
    Error::new(ErrorKind::PermissionDenied, "leads out of the folder it has to stay in")
}

/// `name`, taken from the folder `from`, where that lies in `root`: a full path, a drive, a share, a `..` out of `root`
/// and any link on the way are refused. Decided part by part before anything is opened: only asking whether a file is
/// there makes Windows sign in to the computer a share or a link names.
pub fn within(root: &Path, from: &Path, name: &Path) -> Result<PathBuf> {
    let mut at = from.to_path_buf();
    // On every system, so that a file is refused on the one it was not written on too.
    if name.to_string_lossy().starts_with(['/', '\\']) {
        return Err(outside());
    }
    for part in name.components() {
        let went = match part {
            Component::CurDir => true,
            Component::ParentDir => at.pop(),
            Component::Normal(part) => {
                at.push(part);
                true
            }
            Component::Prefix(_) | Component::RootDir => false,
        };
        let link = |at: &Path| std::fs::symlink_metadata(at).is_ok_and(|m| m.file_type().is_symlink());
        if !went || !at.starts_with(root) || link(&at) {
            return Err(outside());
        }
    }
    Ok(at)
}

/// The path to open for `path`: itself, or in a confined process where it lies in its folder (`within`). A name of
/// something built in that got here is one there is not, and no path.
pub fn place(path: &Path) -> Result<PathBuf> {
    if path.to_string_lossy().starts_with("builtin:") {
        return Err(Error::new(ErrorKind::NotFound, "nothing built in has this name"));
    }
    CONFINED.get().map_or_else(|| Ok(path.to_path_buf()), |(root, from)| within(root, from, path))
}

/// The largest file read whole: CAD of a whole plant and long measurements stay below it, and a wrong pick (a disk
/// image, a film) is refused before it fills the memory.
const LARGEST: u64 = 1 << 30;
/// The largest text (config, task, path, price list): what is parsed from it takes many times its size.
const LARGEST_TEXT: u64 = 256 << 20;

/// `std::fs::read`, of a file that may be opened (`place`) and is no larger than `LARGEST`; so the next ones.
pub fn read(path: impl AsRef<Path>) -> Result<Vec<u8>> {
    read_up_to(path.as_ref(), LARGEST)
}

pub fn read_to_string(path: impl AsRef<Path>) -> Result<String> {
    let bytes = read_up_to(path.as_ref(), LARGEST_TEXT)?;
    String::from_utf8(bytes).map_err(|_| Error::new(ErrorKind::InvalidData, "stream did not contain valid UTF-8"))
}

fn read_up_to(path: &Path, largest: u64) -> Result<Vec<u8>> {
    let too_large = |bytes: String| {
        let why = format!("the file is too large to be read here: {bytes}, at most {} MB", largest >> 20);
        Error::new(ErrorKind::FileTooLarge, why)
    };
    let file = std::fs::File::open(place(path)?)?;
    let length = file.metadata()?.len();
    if length > largest {
        return Err(too_large(format!("{} MB", length.div_ceil(1 << 20))));
    }
    let mut bytes = Vec::with_capacity(length as usize);
    // Counted as it is read too: a device states no length, and a file may grow.
    file.take(largest + 1).read_to_end(&mut bytes)?;
    if bytes.len() as u64 > largest { Err(too_large("it has no end so far".into())) } else { Ok(bytes) }
}

pub fn create_dir_all(path: impl AsRef<Path>) -> Result<()> {
    std::fs::create_dir_all(place(path.as_ref())?)
}

/// What lies in the folder `path`, as paths that start with it.
pub fn entries(path: &Path) -> Result<Vec<PathBuf>> {
    std::fs::read_dir(place(path)?)?.map(|entry| Ok(path.join(entry?.file_name()))).collect()
}

/// A new, empty file beside `path` (in the same folder, so that a rename moves it over `path`), its name ending in
/// `path`'s, so that its extension is `path`'s. The name is not secret: it is created only where nothing is, so that a
/// file or link already at it (one planted to make the write go elsewhere) is never opened, and the next name is tried.
pub fn create_beside(path: &Path) -> Result<(PathBuf, std::fs::File)> {
    let path = &target_of(&place(path)?);
    let name = path.file_name().ok_or_else(|| Error::other("no file name"))?;
    for n in 0..100 {
        let mut temp_name = std::ffi::OsString::from(format!(".{}-{n}-", std::process::id()));
        temp_name.push(name);
        let temp = path.with_file_name(temp_name);
        match std::fs::OpenOptions::new().write(true).create_new(true).open(&temp) {
            Ok(file) => return Ok((temp, file)),
            Err(e) if e.kind() == ErrorKind::AlreadyExists => {}
            Err(e) => return Err(e),
        }
    }
    Err(Error::new(ErrorKind::AlreadyExists, "no free temporary name beside the file"))
}

/// The file `path` stands for: where a link points, so that a write replaces the file and not the link; `path` itself
/// where nothing is yet.
fn target_of(path: &Path) -> PathBuf {
    std::fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf())
}

/// The temporary file renamed over `path` when `done` is Ok (with the permissions of the file it replaces), removed when
/// anything failed.
pub fn finish(temp: &Path, path: &Path, done: Result<()>) -> Result<()> {
    let done = done.and_then(|()| {
        let path = &target_of(&place(path)?);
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
pub fn write_atomic_via(path: &Path, write: impl FnOnce(&Path) -> Result<()>) -> Result<()> {
    let (temp, file) = create_beside(path)?;
    drop(file);
    let done = write(&temp);
    finish(&temp, path, done)
}

/// `write_atomic_via` for a writer that takes the open file.
pub fn write_atomic_with(path: &Path, write: impl FnOnce(&mut std::fs::File) -> Result<()>) -> Result<()> {
    let (temp, mut file) = create_beside(path)?;
    let done = write(&mut file).and_then(|()| file.flush()).and_then(|()| file.sync_all());
    drop(file);
    finish(&temp, path, done)
}

/// `bytes` as the whole content of `path`, by `write_atomic_with`.
pub fn write_atomic(path: &Path, bytes: impl AsRef<[u8]>) -> Result<()> {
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

    /// 5 bytes against caps of 5 and 4: what is as large as the cap is read, one byte more is refused, by its kind and
    /// with the cap in the message (1 GB and 256 MB for the two public readers).
    #[test]
    fn a_file_over_the_cap_is_refused_before_it_is_read() {
        let file = folder("cap").join("a.bin");
        std::fs::write(&file, b"12345").unwrap();
        assert_eq!(read_up_to(&file, 5).unwrap(), b"12345");
        assert_eq!(read_up_to(&file, 4).unwrap_err().kind(), ErrorKind::FileTooLarge);
        // Sparse: its length is stated, and nothing of it is written or read.
        std::fs::File::options().write(true).open(&file).unwrap().set_len(LARGEST + 1).unwrap();
        assert!(read(&file).unwrap_err().to_string().contains("at most 1024 MB"));
        assert!(read_to_string(&file).unwrap_err().to_string().contains("at most 256 MB"));
        std::fs::remove_file(&file).unwrap();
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

    /// Whatever spells a way out is refused, also `..` after a folder and a link; what stays is found. No host is asked:
    /// the share is refused by its name alone.
    #[test]
    fn a_name_stays_in_its_folder() {
        let root = folder("within");
        let from = root.join("files");
        std::fs::create_dir_all(from.join("a")).unwrap();
        let refused = |name: &str| within(&root, &from, Path::new(name)).is_err();
        for name in [
            "/x",
            r"\x",
            r"\\host.invalid\share\x",
            "//host.invalid/share/x",
            "../../x",
            "a/../../../x",
            "a/../../../within/x",
        ] {
            assert!(refused(name), "{name}");
        }
        assert!(!cfg!(windows) || (refused("C:/x") && refused("C:x") && refused(r"a\..\..\..\x")));
        for (name, at) in [("a/x.csv", "files/a/x.csv"), ("./a/../x", "files/x"), ("../results/x", "results/x")] {
            assert_eq!(within(&root, &from, Path::new(name)).unwrap(), root.join(at), "{name}");
        }
        // With no folder above it, `..` is no way back to the start.
        assert!(within(Path::new(""), Path::new(""), Path::new("../x")).is_err());
        #[cfg(unix)]
        {
            std::os::unix::fs::symlink("/", from.join("link")).unwrap();
            assert!(refused("link/etc/passwd") && refused("link"));
        }
        assert!(read("builtin:/../files.rs").is_err());
        let _ = std::fs::remove_dir_all(&root);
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
