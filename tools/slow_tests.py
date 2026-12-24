"""Writes the slow tests into .config/nextest.toml: those that took longer than THRESHOLD seconds in a full run's JUnit
report (`cargo nextest run --workspace --cargo-profile quick --exclude sim-py --profile full` writes target/nextest/full/junit.xml).
The default profile leaves them out (`cargo nextest run` takes a few minutes); the profiles `full` and `ci-full` (CI's
full run) run them. The filter names each test exactly, so that a test it does not name (a new one, or one renamed
or split into one test per machine) is run until the next rewrite, not left out. Several reports (CI's partitions,
artifacts junit-*) are read together.

With --ci the reports are CI's (the full run's artifacts junit-*): the pull requests' profile `ci` leaves out every
test that took longer than CI_THRESHOLD seconds on a runner there, and those the default leaves out, so that a pull
request's run stays within 10 minutes.

    python tools/slow_tests.py [target/nextest/full/junit.xml ...]
    python tools/slow_tests.py --ci junit-*/junit.xml
"""
import glob
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

THRESHOLD = 20.0
CI_THRESHOLD = 5.0
CONFIG = Path(__file__).resolve().parent.parent / ".config" / "nextest.toml"
BEGIN, END = "# The default filter, written by tools/slow_tests.py:", "# End of the default filter."
CI_BEGIN, CI_END = "# The pull requests' filter, written by tools/slow_tests.py --ci:", "# End of the pull requests' filter."
# What no profile but CI's last step runs (see the comment above the profile `full`).
SWEEPS = (
    "(package(sim-machines) & binary(control) & test(/^across_the_bounds::/))"
    " | test(=the_exct_30_config_passes_settling_at_the_worst_corner_of_its_bounds)"
)
NAMED = re.compile(r"\(binary_id\(=([^)]+)\) & test\(=([^)]+)\)\)")


def slow_tests(junits: list[Path], threshold: float, before: str) -> set[tuple[str, str]]:
    """Those over the threshold, and those `before` names of a binary that no report has: CI's PLC tests run in a job without one."""
    out, reported = set(), set()
    for junit in junits:
        for case in ET.parse(junit).getroot().iter("testcase"):
            reported.add(case.get("classname", ""))
            if float(case.get("time", "0")) > threshold:
                out.add((case.get("classname", ""), case.get("name", "")))
    return out | {(binary, name) for binary, name in NAMED.findall(before) if binary not in reported}


def between(text: str, begin: str, end: str) -> str:
    found = re.search(re.escape(begin) + r"(.*?)" + re.escape(end), text, flags=re.S)
    if not found:
        sys.exit(f"{CONFIG}: no block between the markers {begin!r} and {end!r}")
    return found.group(1)


def filterset(tests: list[tuple[str, str]]) -> str:
    return "\n| ".join(f"(binary_id(={binary}) & test(={name}))" for binary, name in tests)


def write(text: str, begin: str, end: str, block: str) -> str:
    new, n = re.subn(re.escape(begin) + r".*?" + re.escape(end), lambda _: block, text, flags=re.S)
    if n != 1:
        sys.exit(f"{CONFIG}: no block between the markers {begin!r} and {end!r}")
    return new


def main() -> None:
    ci = "--ci" in sys.argv[1:]
    args = [a for a in sys.argv[1:] if a != "--ci"]
    # PowerShell does not expand wildcards: do it here (a name that matches nothing stays, and fails by its name).
    junits = [Path(m) for a in args for m in glob.glob(a) or [a]] or [Path("target/nextest/full/junit.xml")]
    text = CONFIG.read_text(encoding="utf-8")
    if ci:
        slow = slow_tests(junits, CI_THRESHOLD, between(text, CI_BEGIN, CI_END))
        tests = sorted(slow | set(NAMED.findall(between(text, BEGIN, END))))
        block = f'{CI_BEGIN}\ndefault-filter = """\nnot ({SWEEPS})\n& not (\n{filterset(tests)}\n)\n"""\n{CI_END}'
        text = write(text, CI_BEGIN, CI_END, block)
        print(f"{len(tests)} tests left out of a pull request's run (over {CI_THRESHOLD} s on a runner, or the default's)")
    else:
        tests = sorted(slow_tests(junits, THRESHOLD, between(text, BEGIN, END)))
        block = f'{BEGIN}\ndefault-filter = """\nnot ({SWEEPS})\n& not (\n{filterset(tests)}\n)\n"""\n{END}'
        text = write(text, BEGIN, END, block)
        print(f"{len(tests)} slow tests (over {THRESHOLD} s)")
    CONFIG.write_text(text, encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
