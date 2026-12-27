#!/usr/bin/env python3
"""Starts the jobs again that GitHub gave no runner (.github/workflows/rerun.yml, every hour).

GitHub ends a job nobody took after 15 minutes as "cancelled" ("The job was not acquired by Runner of type hosted even
after multiple attempts"; macOS, 24 December 2026). Such a job says nothing about the code: its run stays red until a
runner has really run it. A run with one real failure is left alone, so that no red test is repeated until it is green.

    python tools/rerun_without_runner.py OWNER/REPO    (gh signed in, the rights actions: write and checks: read)
    python tools/rerun_without_runner.py test
"""

import datetime
import json
import subprocess
import sys

WORKFLOWS = ["ci.yml", "packages.yml", "release.yml"]
# An hour apart: half a day of waiting for a runner, then a person has to look.
ATTEMPTS = 12
NOT_ACQUIRED = "not acquired by Runner"
# Judges the other jobs, and is red because of them.
SUMMARY = "ci-ok"


def gh(*args):
    return subprocess.run(["gh", "api", *args], check=True, capture_output=True, text=True, encoding="utf-8").stdout


def waited(job, messages):
    """Whether no runner took this job, by GitHub's own words (a job a person cancelled in the queue looks the same)."""
    return job["conclusion"] == "cancelled" and not job["steps"] and any(NOT_ACQUIRED in m for m in messages(job))


def without_runner(jobs, messages):
    """The names of the jobs no runner took, or none where another job failed by itself. A job that ended at the
    download of an artifact ran no check: the job that makes the artifact is the one to judge."""
    names = []
    for job in jobs:
        if job["name"] == SUMMARY or job["conclusion"] in ("success", "skipped"):
            continue
        failed = [s["name"] for s in job["steps"] if s["conclusion"] == "failure"]
        if waited(job, messages):
            names.append(job["name"])
        elif not failed or not all("download-artifact" in name for name in failed):
            return []
    return names


def main(repo):
    since = (datetime.datetime.now(datetime.timezone.utc) - datetime.timedelta(days=2)).strftime("%Y-%m-%d")

    def messages(job):
        return [a["message"] for a in json.loads(gh(f"repos/{repo}/check-runs/{job['id']}/annotations"))]

    for workflow in WORKFLOWS:
        path = f"repos/{repo}/actions/workflows/{workflow}/runs?status=completed&created=%3E%3D{since}&per_page=50"
        for run in json.loads(gh(path))["workflow_runs"]:
            if run["conclusion"] in ("success", "skipped"):
                continue
            pages = gh("--paginate", f"repos/{repo}/actions/runs/{run['id']}/jobs?per_page=100", "--jq", ".jobs[]")
            names = without_runner([json.loads(line) for line in pages.splitlines()], messages)
            if not names:
                continue
            if run["run_attempt"] >= ATTEMPTS:
                print(f"::warning::{run['html_url']}: still no runner after {ATTEMPTS} attempts: {', '.join(names)}")
                continue
            print(f"{run['html_url']}: no runner took {', '.join(names)}; started again")
            gh("--method", "POST", f"repos/{repo}/actions/runs/{run['id']}/rerun-failed-jobs")


def test():
    def job(name, conclusion, steps=(), message=""):
        steps = [{"name": n, "conclusion": c} for n, c in steps]
        return {"name": name, "conclusion": conclusion, "steps": steps, "message": message}

    def names(*jobs):
        return without_runner(jobs, lambda j: [j["message"]])

    lost = job("test (macos-latest, 1)", "cancelled", message=f"The job was {NOT_ACQUIRED} of type hosted")
    summary = job("ci-ok", "failure", [("Every job passed or was left out", "failure")])
    after = job("package (macos-latest)", "failure", [("Run actions/checkout", "success"), ("Run actions/download-artifact@9", "failure")])
    good, left_out = job("lint", "success"), job("sweeps", "skipped")
    # Run 51604303235, and Packages 51599894889 as it goes now.
    assert names(lost, summary, good, left_out) == ["test (macos-latest, 1)"]
    assert names(lost, after, good) == ["test (macos-latest, 1)"]
    # The build itself had no runner: its tests are not in the run (ci.yml, job "archives").
    built = job("build (macos-latest)", "cancelled", message=f"The job was {NOT_ACQUIRED} of type hosted")
    told = job("ci-ok", "failure", [("Jobs no runner took", "success"), ("NOT TESTED: no runner (no check failed)", "failure")])
    assert names(built, told, job("archives", "success"), good, left_out) == ["build (macos-latest)"]
    # A red test beside it, a job over its time, one a person cancelled in the queue: nothing is started again.
    assert names(lost, job("test (ubuntu-latest, 1)", "failure", [("Test", "failure")])) == []
    assert names(lost, job("build", "cancelled", [("Build", "cancelled")])) == []
    assert names(job("test (macos-latest, 1)", "cancelled")) == []
    assert names(good, summary) == []
    print("ok")


if __name__ == "__main__":
    test() if sys.argv[1:] == ["test"] else main(sys.argv[1])
