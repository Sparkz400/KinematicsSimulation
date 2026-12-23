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

# main's push run leaves a check "ci-ok" on the commit. Its run may still be going (Windows and macOS too, up to an hour
# with a cold cache): ci-ok is made only when the other jobs are done, so none yet means wait too.
state=pending
for _ in $(seq "$($strict && echo 90 || echo 1)"); do
  state=$(gh api "repos/$GITHUB_REPOSITORY/commits/$GITHUB_SHA/check-runs?check_name=ci-ok" --jq '
    .check_runs | if any(.[]; .conclusion == "success") then "passed"
    elif length == 0 or any(.[]; .status != "completed") then "pending" else "failed" end')
  if [ "$state" != pending ] || ! $strict; then break; fi
  sleep 60
done
[ "$state" = passed ] || refuse "ci-ok on $GITHUB_SHA: $state"

runs_of() {
  gh run list --repo "$GITHUB_REPOSITORY" --workflow "$1" --event workflow_dispatch --commit "$GITHUB_SHA" --status success --json databaseId --jq length
}
case "$GITHUB_REF" in
  refs/tags/*)
    [ "$(runs_of release.yml)" -gt 0 ] ||
      refuse "no dry run passed on this commit: run the workflow Release by hand on main, then start this run again" ;;
esac
[ "$(runs_of ci.yml)" -gt 0 ] || echo "::warning::the full tests did not run by hand or on a Saturday on this very commit"
echo "all that must hold holds, or is said above"
