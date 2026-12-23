#!/usr/bin/env bash
# What must hold before release.yml and publish-python.yml build anything (docs/development/signing.md, "A release"):
# the versions agree, the commit is on main, its CI is green, and, for a tag, the dry run of release.yml passed on this
# very commit. On a branch other than main it only says what does not hold: nothing of such a run can be published.
# Needs a checkout with the whole history (origin/main), GH_TOKEN and GitHub's own variables.
set -euo pipefail
strict=false
case "$GITHUB_REF" in refs/heads/main | refs/tags/*) strict=true ;; esac
refuse() {
  if $strict; then echo "::error::$1"; exit 1; fi
  echo "::warning::$1"
}

version=$(sed -n 's/^version = "\(.*\)"/\1/p' Cargo.toml | head -n 1)
echo "version $version, commit $GITHUB_SHA"
case "$GITHUB_REF" in
  refs/tags/*) [ "$GITHUB_REF" = "refs/tags/v$version" ] || refuse "tag ${GITHUB_REF#refs/tags/} but Cargo.toml has $version" ;;
esac
grep -qx "version: $version" CITATION.cff || refuse "CITATION.cff does not say version $version"
grep -qF "## [$version]" CHANGELOG.md || refuse "CHANGELOG.md has no section for $version"
git merge-base --is-ancestor "$GITHUB_SHA" origin/main || refuse "the commit is not on main"

# The state of a workflow's runs for this commit on main, started by one of the events named: passed, pending (none yet
# counts as that) or failed. Asked of the runs themselves, not of a check called ci-ok: ci.yml's Monday run (schedule)
# leaves a green ci-ok without a test. On main, and only there and on a tag, this script is strict, so a dry run found on
# main passed it as such; a side branch's or a tag's run by hand is not on main.
state_of() {
  gh api "repos/$GITHUB_REPOSITORY/actions/workflows/$1/runs?head_sha=$GITHUB_SHA&branch=main&per_page=100" --jq '
    [.workflow_runs[] | select(.head_branch == "main" and (.event | IN('"$2"')))]
    | if any(.[]; .conclusion == "success") then "passed"
    elif length == 0 or any(.[]; .status != "completed") then "pending" else "failed" end'
}

# main's push run may still be going (Windows and macOS too, up to an hour with a cold cache).
state=pending
for _ in $(seq "$($strict && echo 90 || echo 1)"); do
  state=$(state_of ci.yml '"push", "workflow_dispatch"')
  if [ "$state" != pending ] || ! $strict; then break; fi
  sleep 60
done
[ "$state" = passed ] || refuse "the tests (ci.yml, by push or by hand on main) on $GITHUB_SHA: $state"

case "$GITHUB_REF" in
  refs/tags/*)
    state=$(state_of release.yml '"workflow_dispatch"')
    [ "$state" = passed ] ||
      refuse "the dry run on this commit: $state. Run the workflow Release by hand on main, then start this run again" ;;
esac
[ "$(state_of ci.yml '"workflow_dispatch"')" = passed ] ||
  echo "::warning::the full tests did not pass by hand or on a Saturday on this very commit"
echo "all that must hold holds, or is said above"
