#!/usr/bin/env sh
# Counts the work of a simulated second per machine (crates/sim-machines/tests/work.rs) in a build with the compiler's
# coverage counters, and compares it with crates/sim-machines/tests/work.txt; UPDATE_WORK=1 writes that file.
# Run from anywhere: sh tools/work.sh. Honours CARGO_TARGET_DIR.
set -eu
cd "$(dirname "$0")/.."
# The counters' own report at the process' end is not needed.
export LLVM_PROFILE_FILE="${CARGO_TARGET_DIR:-target}/work.profraw"
export RUSTFLAGS="-Cinstrument-coverage --cfg ks_work"
exec cargo test --release --locked -p sim-machines --test work -- --nocapture
