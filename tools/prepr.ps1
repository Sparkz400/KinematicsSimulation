# The one local run before a pull request: what CI's fast run checks, once, in the order of cost. While working, run
# `cargo check -p <crate>` instead; this script is for the end. Stops at the first red step.
# A pull request goes red for one of two reasons: a check this script runs (so run it), or main moved since the
# branch left it and the two changes disagree (the first step: be on top of origin/main, then everything below tests
# the merged result).
$ErrorActionPreference = "Stop"
Set-Location (Split-Path $PSScriptRoot -Parent)

function Step($name, [scriptblock]$cmd) {
    Write-Host "== $name" -ForegroundColor Cyan
    & $cmd
    if ($LASTEXITCODE -ne 0) { throw "$name failed (exit $LASTEXITCODE)" }
}

Step "on top of origin/main" {
    git fetch origin main --quiet
    if ($LASTEXITCODE -ne 0) { throw "git fetch origin main failed: origin/main may be stale, so this check would prove nothing (offline?)" }
    git merge-base --is-ancestor origin/main HEAD
    if ($LASTEXITCODE -ne 0) { Write-Host "origin/main has commits this branch lacks: merge or rebase it first, then run again" }
}
Step "fmt"      { cargo fmt --all --check }
# Seconds, so early; needs jsonschema as CI installs it (pip install jsonschema==4.26.0).
Step "catalogue" { Push-Location catalog; try { python tools/catalog.py validate; if ($LASTEXITCODE -eq 0) { python -m unittest discover -s tools/tests } } finally { Pop-Location } }
Step "german docs" { python tools/check_docs.py test; if ($LASTEXITCODE -eq 0) { python tools/check_docs.py } }
Step "clippy"   { cargo clippy --workspace --release --all-targets --locked --exclude sim-py -- -D warnings }
Step "licences" { python tools/third_party_licenses.py; if ($LASTEXITCODE -eq 0) { git diff --exit-code THIRD-PARTY-LICENSES.md } }
Step "deny"     { cargo deny check }
Step "wasm"     { cargo check -p sim-wasm --profile wasm --locked --target wasm32-unknown-unknown }
Step "tests"    { cargo nextest run --workspace --cargo-profile quick --exclude sim-py }
Step "doctests" { cargo test --doc --workspace --release --exclude sim-py }
Write-Host "== all green: open the pull request" -ForegroundColor Green
Write-Host "Not run here (CI does): the sim-py clippy and pytest, the FMU check, Linux. Change one of those: build it by hand."
