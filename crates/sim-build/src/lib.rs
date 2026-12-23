//! Which source this program was built from: git's commit, and whether the source had been changed since. A crate of its
//! own that only the front ends use, so that a commit rebuilds them alone and not the libraries.

/// The commit's hash; `None` for a build without git (a source archive).
pub const COMMIT: Option<&str> = option_env!("SIM_BUILD_COMMIT");

/// The crates, the catalogue or the manifests differed from the commit.
pub const MODIFIED: bool = option_env!("SIM_BUILD_MODIFIED").is_some();
