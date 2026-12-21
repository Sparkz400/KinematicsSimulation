# Working in this repository

House rules (evidence first, configs not code, i18n keys, pinned dependencies) are in `CONTRIBUTING.md`; read it.

## The development loop: check while working, test once at the end

The workspace builds bevy and ~28 crates and its physics tests run optimised, so every test run costs minutes.

- **While working**, after an edit run only `cargo check -p <crate>` (seconds). Add `cargo clippy -p <crate>` when a
  change is done. Do **not** run the workspace tests, `cargo test`, or `nextest` after each edit.
- **Need one test** (a new test, or one a fix must turn green): `cargo nextest run --cargo-profile quick -p <crate> -E 'test(=name)'`.
  CONTRIBUTING rule 2 still holds: see it fail without the fix.
- **At the end**, once, before the pull request: `pwsh tools/prepr.ps1` (on top of origin/main, fmt, clippy, licences, deny, wasm, the fast tests, doctests: what CI
  runs for Rust). Do not repeat it after every small fix; fix, `cargo check`, and run it again only when done.
- Slow tests (over 20 s) are left out of the default profile on purpose; CI runs them by hand only, before a release. Run them only when the
  change touches what they cover (`--profile full`, see CONTRIBUTING).

## Parallel sessions

Several sessions may edit this checkout; larger work goes in its own worktree and branch. Each worktree builds in its
own cargo profile inside a shared target dir, or in its own target dir. Never commit unless asked.
