# Contributing

Thank you for helping. The simulator is only worth something if its numbers can be trusted, so the house rules
below are about evidence first and code second.

## House rules

1. **Every physics change has a hand calculation as its test.** Work the expected value out by hand (or with an
   independent tool such as the SciPy reference in `crates/machine-t-gantry/reference/`), write the numbers and the
   formula into the test's comment, and compare the simulation against them with a stated tolerance. A test that
   only checks "it runs" or compares the simulator with itself is not enough.
2. **Every fix is reviewed by experiment.** Before a fix counts, the test that covers it must be seen to fail with
   the fix taken out (take the change out by hand, run the test, put it back). Say in the pull request that you did.
   Reviews work the same way: find a defect by running something, not by reading alone.
3. **No text for the user in code.** Every label, signal name and message has a key with a German *and* an English
   entry in the crate's `i18n/en.ftl` and `i18n/de.ftl`. The tests fail when one is missing.
4. **Values belong in configs.** Machine parameters live in the machine's TOML config, with units in the key names,
   each marked with its source (`[catalogue]`, `[derived]`, `[chosen]`, `[estimate]`, ..., see
   `docs/integrations.md`; a test refuses a number without); an estimate gets a low and a high value in `[bounds]`. No
   magic numbers for a machine in Rust code.
5. **No machine name outside its own crate**, except the registration list in `sim-machines`. Front ends and
   components work from what the machine supplies (signal list, axes, scene). `sim-machines/tests/architecture.rs`
   checks this and the direction of dependencies (a crate depends only on crates below it).
6. **Dependencies are pinned with `=`** in the root `Cargo.toml` and upgraded deliberately. After adding or upgrading
   one, run `python tools/third_party_licenses.py` and commit the new `THIRD-PARTY-LICENSES.md`; it fails on GPL,
   LGPL, AGPL or an unknown licence. Dependabot proposes new versions once a month, one pull request each for Cargo,
   pip and the actions; on the Cargo one run that script too. Bevy and egui are raised by hand.
7. **Each effect has its own switch** (`effects.<name>`), so its contribution can be seen alone.
8. **Docs move with the numbers.** When a shipped figure changes, update the user guide, the config or model
   reference, `docs/validation.md` and `docs/development/PROGRESS.md` in the same change, and the German twin in
   `docs/de/` of each. `python tools/check_docs.py` names what differs between the two languages.

## Before a pull request

```
cargo nextest run --workspace --cargo-profile quick --exclude sim-py
cargo test --doc --workspace --release --exclude sim-py
cargo clippy --workspace --release --all-targets --exclude sim-py -- -D warnings
cargo fmt --all --check
```

Code is formatted with rustfmt (`rustfmt.toml`: 120 characters a line); CI refuses unformatted code and any clippy
warning.

The physics tests integrate millions of steps, so they run optimised. The build profile `quick` (root `Cargo.toml`) is
release built incrementally: after a change only what changed is compiled again. [cargo-nextest](https://nexte.st)
(`cargo install cargo-nextest --locked`) runs the tests of all binaries at once; its settings are in
`.config/nextest.toml`. It does not run doctests, hence the second line.

Cargo never deletes what an older state of the code built: `target/` grows to tens of gigabytes. To make room, while no
build is running (`--dry-run` only says how much it is):

```
cargo clean --workspace --profile quick
cargo clean --profile quick
```

The first drops what the crates of this repository built in that profile, old and new, and keeps the dependencies, whose build
is the long one; the second drops the whole profile. `dev` (what `cargo check` writes) and `release` go the same way. Cargo's own
collection of the old files alone (`cargo clean gc`, nightly) covers its download cache, not `target/`.

Its default profile runs the fast tests: it leaves out every test that takes over 20 s, written into its filter by
`tools/slow_tests.py` from the timings of a full run. A pull request and a push to main run fewer in CI (profile `ci`:
none that took over 5 s on a runner either). Every test (the profile `full` locally, `ci-full` in CI; hours) runs in
CI every Saturday where main changed since the last time (`weekly.yml`), by hand (Actions, CI, "Run workflow") and on a
pull request with the label `full-tests`: before a release, and for a change to the physics before its merge. The full run in CI runs the long sweeps too: the velocity loops' margins across the bounds (`across_the_bounds::*` in the control tests
of sim-machines) and the EXCT-30's search for the worst corner of its bounds, which no profile runs by itself. The
filter names each slow test exactly, so a new or renamed test (or a check split into one test per machine,
`<check>::machine_06`) runs in the default profile until the list is written again.

```
cargo nextest run --workspace --cargo-profile quick --exclude sim-py --profile full
python tools/slow_tests.py
cargo nextest run --workspace --cargo-profile quick --exclude sim-py --ignore-default-filter -E "(package(sim-machines) & binary(control) & test(/^across_the_bounds::/)) | test(=the_exct_30_config_passes_settling_at_the_worst_corner_of_its_bounds)" --test-threads 1
```

The first runs every test and writes their times to `target/nextest/full/junit.xml`; the second puts the ones over
20 s into the default filter again; the third runs the sweeps. One test:
`cargo nextest run --cargo-profile quick -p sim-machines -E 'test(=every_effect_switch_changes_the_traces)'`. sim-py
is built and tested with maturin (see the CI workflow).

### Pictures without a window

`crates/sim-app/src/pictures.rs` draws the app's 3D view off screen, with no window, and writes every machine and machine
file from two sides as PNG files. It needs a graphics card, so no test run does it by itself. After a change to a
`scene`, look at the machine:

```
SIM_PICTURES=<folder> SIM_PICTURES_OF=winder,machines/scara.toml cargo nextest run --cargo-profile quick -p sim-app --run-ignored only -E 'test(=pictures::every_machine_from_two_sides)'
```

`SIM_PICTURES_OF` leaves the others out; `SIM_PICTURES_AT` is the second of the cycle; `SIM_PICTURES_NEAR=motor:1:4` goes
four times as near to the second motor; `SIM_PICTURES_SET=a.b=1;c.d=2` sets config values first; `SIM_PICTURES_SHOW`
switches the view's own (`section=x:0;reach;high`); `SIM_PICTURES_EXPORT` (`still`, `traced`, `film`, ...) makes the export's
picture as well. `SIM_PICTURES_FRAMES=600` measures wall time through GPU completion after 60 warm-up frames.
It prints median, nearest-rank p95 and p99, maximum, frames over 1/60 s, the longest late streak, scene clock
lag and GPU time by pass. This serial off-screen measurement defaults to 2560 × 1440 without presentation or
monitor sync. Use `SIM_PICTURES_WINDOW=3840x2160` for the benchmark window. `SIM_PICTURES_SIZE` controls
the separate export. `SIM_PICTURES_SHOW=high;adaptive;planned;xray` exercises automatic quality reduction
and both path overlays. `SIM_PICTURES_TIMING_ONLY=1` skips PNG readback during a benchmark. The test
reports the GPU wait for setup separately, then the 60 warm-up frames and finally the timed frames.
See the file header for the other switches. The export itself has a test on the graphics card, `test(=window_tests::export::pictures_and_films_are_drawn_on_a_card)`,
run in the same way. The tests of
`crates/sim-machines/tests/drawing.rs` check what a picture cannot: that nothing floats, that a belt runs as fast as its
pulleys' faces, and that rods end on their joints.

### CI

`.github/workflows/ci.yml` runs on every pull request and every push to main, each check a job of its own, so that a
red one hides none of the others, within some 20 minutes with a warm cache. Linux always; Windows builds and runs the
fast tests where the change touches what is compiled or tested (job `plan`), and on main; macOS (arm64) on main. The
label `macos` adds macOS to a pull request, the label `windows` the clippy, doctests and Python tests on Windows; set
that one for a change to what differs there (`sim-app`, `sim-fmi`, `sim-opcua`, the file writer
`crates/sim-core/src/files.rs`). On Mondays the job `deny` runs alone, for new advisories. The one check main requires is `ci-ok`, green when every job passed or was left out on purpose.
GitHub drops a job that no runner took within 15 minutes (macOS at busy times). It was not tested, so `ci-ok` is not green: it
ends at its step "NOT TESTED: no runner", names the job, and says so apart from what failed. Where that job was the build, the
tests of its platform are left out (job `archives`) instead of failing without their binaries; `rerun.yml` starts such jobs again every hour, up to 12 attempts, and only where
nothing else in the run failed (`tools/rerun_without_runner.py`).
The tests run on Windows before the pull request: `pwsh tools/prepr.ps1` (see above).

- `lint`: `cargo fmt --check` and clippy, without waiting for any test; red in the first minutes.
- `build`: every test binary, built once and packed with `cargo nextest archive`.
- `test`: the archive run in partitions, each on a runner of its own (in the fast run 2 on Linux and macOS, 3 on
  Windows; in the full run 12 on Linux, with the fast tests on the others), with the profile `ci` (fast tests) or `ci-full` (all). In the full run every partition
  keeps its `junit.xml` as an artifact `junit-<os>-<k>`; `python tools/slow_tests.py --ci junit-*/junit.xml` writes the
  pull requests' list from them (the tests over 5 s on a runner, CI's runners have 4 cores), and without `--ci` the
  default's list as from a local full run.
- `plc`: the OPC UA tests that run against the wall clock, one at a time (not on macOS, whose runners are too slow).
- `sweeps` (the full run only): the long sweeps in seventeen groups (the slowest machines each alone), the
  last taking every sweep the others do not name; a group may take up to GitHub's 6 hours.
- `doctests`, `python` (wheel, clippy of sim-py, pytest with one worker per core, the FMU check with fmpy,
  CAD mass tests; the tests marked slow only in the full run), `deny`, `wasm`.
- `work`: the work of a simulated second of every machine, counted, not timed (`crates/sim-machines/tests/work.rs`:
  allocations, and the code regions run as the compiler's coverage counters have them), against `tests/work.txt` beside
  it; more than a tenth above it fails, on any runner. `sh tools/work.sh` does the same locally. A change that needs more
  work on purpose, or saves some, writes the file anew with `UPDATE_WORK=1 sh tools/work.sh`; the pull request says why.

On Linux the jobs that run the archive wait for the Linux `build` alone; the tests on Windows and macOS (`test-others`)
wait for `build-others` and `archives`, and run even when the other platform's build failed.

`.github/workflows/bench.yml` runs the Criterion benchmarks of `crates/sim-machines/benches` (one step and one pass of
the default cycle per machine, building and changing a simulation, a time-optimal plan, a search on one and on all
processors; not the analysis, minutes a machine) on every push to main that touches the code, and by hand.
It compares each median with the last run on main (`tools/bench_compare.py`, the baseline kept in the Actions cache) and
warns, in the job summary, about every bench more than 15 % slower whose 95 % interval lies wholly above the baseline's.
It never fails: shared runners differ by 10 to 20 % between runs. Since each run on main becomes the next baseline, a
slowdown in steps of under 15 % passes unwarned here (the job `work` holds the total); compare against an older commit by hand on a quiet machine (`cargo
bench -p sim-machines --bench simulate -- --save-baseline before`, then `-- --baseline before` after the change).

`.github/workflows/pages.yml` (docs, API docs, sizing page, validation dashboard) runs on main when a release is
published, and by hand, not on every push: the dashboard's tests take hours.

Others run by the clock or by hand only:

- `fuzz.yml` (Mondays): cargo-fuzz on every reader of untrusted files, seeded from the repository's own.
- `coverage.yml` (monthly): the lines the fast tests run, per crate in the summary, line by line in the artifact.
- `mutants.yml` (by hand): changes the code of the files named and lists the changes that none of their tests notices
  (`tools/mutant_plan.py` finds which tests those are).
- `packages.yml` (by hand, on the label `installers`, and in every release): builds the MSI, zip, .deb and tarballs,
  installs, upgrades, runs and removes them on clean systems.
- `release.yml`: on main by hand the dry run of a release, on a tag the draft. How to release, and what must hold
  before: [docs/development/signing.md](docs/development/signing.md#a-release).

### Not on crates.io

The product ships as binaries, an MSI, a .deb, a macOS tarball, FMUs and Python wheels (`release.yml`,
`publish-python.yml`), not as Rust libraries: their interfaces change with every phase and are not kept stable for
outside users. So every crate has `publish = false` in its `Cargo.toml`, and `cargo publish` refuses. A new crate needs
the same line; the job `lint` fails on a crate without it.

## Licence

By contributing you agree that your contribution is licensed under MIT OR Apache-2.0, as the rest of the project,
without additional terms or conditions.
