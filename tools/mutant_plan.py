#!/usr/bin/env python3
"""Which tests cover a file, and into how many jobs its mutants go (.github/workflows/mutants.yml).

Most modules of sim-core and sim-components have their tests in crates/sim-machines/tests, on whole machines: with the
tests of the crate alone nothing noticed any change of ability.rs or linear.rs (24 December 2026). All of sim-machines for
every change would take days, so each file gets:

- the unit tests of its crate, where the module has some or those of another module name it;
- the test files of sim-machines that name the module, at most BINARIES: the one of its own name, then those that name the
  fewest modules besides;
- where there is neither: the same of the modules of its crate that use it. None there either: the plan says so.

A job's `slow` says that some of its tests are left out of a pull request (.config/nextest.toml): what the others miss is
tried again with them.

    python tools/mutant_plan.py FILE...    writes the plan as a table, and as `matrix=...` to $GITHUB_OUTPUT
    python tools/mutant_plan.py test
"""

import json
import os
import re
import subprocess
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TESTS = ROOT / "crates/sim-machines/tests"
BINARIES = 4
# GitHub takes no more jobs in one matrix.
JOBS = 256


def named(text, crate, exports):
    """The modules of `crate` that a test names: `crate::module::...`, `use crate::{module, other::{...}}`, and those of
    the names the crate hands on (`exports`: name -> module)."""
    found = set()
    for at in re.finditer(rf"\b{crate}::", text):
        rest = text[at.end() :]
        if not rest.startswith("{"):
            found.update(re.findall(r"^\w+", rest))
            continue
        depth, word, fresh = 0, "", True
        for c in rest:
            if depth == 1 and fresh and (c.isalnum() or c == "_"):
                word += c
                continue
            if word:
                found.add(word)
                word, fresh = "", False
            depth += {"{": 1, "}": -1}.get(c, 0)
            if c == "{" and depth == 1 or c == "," and depth == 1:
                fresh = True
            if depth == 0:
                break
    return {exports.get(name, name) for name in found}


def exported(lib):
    """The names a crate's lib.rs hands on, with their modules."""
    out = {}
    for module, names in re.findall(r"^pub use (\w+)::(\{[^}]*\}|\w+);", lib, re.M):
        out.update({name: module for name in re.findall(r"\w+", names)})
    return out


def module_of(file):
    """The crate (as Rust names it) and the module of a source file; a file in a module's folder is the module's."""
    parts = Path(file).as_posix().split("/")
    return parts[1].replace("-", "_"), Path(parts[3]).stem


def covering(module, sources, tests, own=True):
    """The arguments that build and run the tests of `module`, and a remark. `sources`: the crate's modules -> text,
    `tests`: the test files of sim-machines -> the modules they name."""
    # Behind a file's first #[cfg(test)] are its tests.
    beside = re.compile(rf"#\[cfg\(test\)\].*\bcrate::{module}\b", re.S)
    unit = "#[test]" in sources[module] or "#[tokio::test" in sources[module] or any(map(beside.search, sources.values()))
    all_named = [t for t, modules in tests.items() if module in modules]
    names = sorted(all_named, key=lambda t: (t != module, len(tests[t]), t))[:BINARIES]
    if unit or names:
        left = len(all_named) - len(names)
        return (["--lib"] if unit else []) + [f"--test={t}" for t in names], f"{left} more name it" if left else ""
    if own:
        users = [m for m, text in sources.items() if m not in (module, "lib") and re.search(rf"\b(crate|super)::{module}\b", text)]
        found = [covering(m, sources, tests, own=False)[0] for m in users]
        # The users' unit tests, or else their test files.
        args = ["--lib"] if any("--lib" in a for a in found) else sorted({a for some in found for a in some})[:BINARIES]
        if args:
            return args, f"no test names it: those of {', '.join(sorted(users))}"
    return [], ""


def read(crate):
    """The modules of a crate -> their text, a module's folder with it."""
    sources = {}
    folder = ROOT / "crates" / crate.replace("_", "-") / "src"
    for path in sorted(folder.rglob("*.rs")):
        name = path.relative_to(folder).parts[0].removesuffix(".rs")
        sources[name] = sources.get(name, "") + path.read_text(encoding="utf-8")
    return sources


def mutants(files):
    """How many changes cargo-mutants makes in each file."""
    command = ["cargo", "mutants", "--list", "--json", *(a for file in files for a in ("--file", file))]
    listed = subprocess.run(command, check=True, stdout=subprocess.PIPE, text=True, encoding="utf-8", cwd=ROOT).stdout
    return Counter(Path(m["file"]).as_posix() for m in json.loads(listed))


def slow(crate, args, config):
    """Whether .config/nextest.toml leaves a test of these binaries out of the fast run."""
    package = crate.replace("_", "-")
    ids = [package if a == "--lib" else "sim-machines::" + a.removeprefix("--test=") for a in args]
    return any(f"binary_id(={i})" in config for i in ids)


def plan(files, per_job, count=mutants):
    rows, jobs, bare, crates = [], [], [], {}
    counts = count(files)
    config = (ROOT / ".config/nextest.toml").read_text(encoding="utf-8")
    for file in files:
        crate, module = module_of(file)
        if crate not in crates:
            sources = read(crate)
            exports = exported(sources.get("lib", ""))
            tests = {p.stem: named(p.read_text(encoding="utf-8"), crate, exports) for p in sorted(TESTS.glob("*.rs"))}
            crates[crate] = (sources, tests)
        changes = counts.get(file, 0)
        if not changes:
            continue
        args, remark = covering(module, *crates[crate])
        if not args:
            bare.append(file)
            continue
        shards = -(-changes // per_job)
        package = crate.replace("_", "-")
        packages = [package] + (["sim-machines"] if any(a.startswith("--test=") for a in args) else [])
        for k in range(shards):
            name = module + (f" {k + 1} of {shards}" if shards > 1 else "")
            job = {"name": name, "file": file, "shard": f"{k}/{shards}", "packages": ",".join(packages)}
            jobs.append(job | {"tests": " ".join(args), "slow": slow(crate, args, config)})
        rows.append((file, changes, shards, " ".join(args), remark))
    return rows, jobs, bare


def test():
    text = "use sim_components::{Sim, linear::{self, Point}, path};\nlet x = sim_components::ability::map();\nsim_componentsx::no::f()"
    assert named(text, "sim_components", {"Sim": "sim"}) == {"sim", "linear", "path", "ability"}
    assert exported("pub use sim::{Sim, Contact};\npub use drive::DriveMode;\n") == {"Sim": "sim", "Contact": "sim", "DriveMode": "drive"}
    assert module_of("crates/sim-components/src/step/read.rs") == ("sim_components", "step")
    sources = {"lib": "", "a": "", "b": "#[test] use crate::c;", "c": "", "d": "", "e": "#[cfg(test)] use crate::f; #[test]", "f": ""}
    tests = {"wide": {"a", "b", "d"}, "narrow": {"a"}, "a": {"a", "b", "c1", "d", "e"}, "x": {"a", "b"}, "y": {"a", "e", "z", "w"}}
    assert covering("a", sources, tests) == (["--test=a", "--test=narrow", "--test=x", "--test=wide"], "1 more name it")
    assert covering("b", sources, {}) == (["--lib"], "")
    assert covering("c", sources, tests) == (["--lib"], "no test names it: those of b")
    assert covering("d", sources, {}) == ([], "")
    assert covering("f", sources, {}) == (["--lib"], "")
    listed = "| (binary_id(=sim-machines::learn) & test(=x))\n| (binary_id(=sim-machines::line) & test(=y))"
    assert [slow("sim_components", a, listed) for a in (["--lib", "--test=learn"], ["--test=lin"], ["--lib"])] == [True, False, False]
    # This repository's: ability has no unit test, only files that name it, its own first; frame's are in path.
    files = [f"crates/sim-components/src/{m}.rs" for m in ("ability", "frame")]
    rows, jobs, bare = plan(files, 100, lambda files: dict.fromkeys(files, 250))
    ability, frame = (r[3].split() for r in rows)
    assert ability[0] == "--test=ability" and frame == ["--lib", "--test=frame"] and not bare
    assert [j["shard"] for j in jobs] == ["0/3", "1/3", "2/3"] * 2 and jobs[0]["packages"] == "sim-components,sim-machines"


def main(files):
    rows, jobs, bare = plan(files, int(os.environ.get("PER_JOB", "80")))
    print("| File | Changes | Jobs | Tests | |\n|---|---|---|---|---|")
    for row in rows:
        print("| " + " | ".join(map(str, row)) + " |")
    print(f"\n{sum(r[1] for r in rows)} changes in {len(jobs)} jobs")
    if bare:
        print("\n**No test found that covers " + ", ".join(bare) + "**: not tried")
        print("::warning::no test found that covers " + ", ".join(bare), file=sys.stderr)
    if not 0 < len(jobs) <= JOBS:
        sys.exit(f"{len(jobs)} jobs, and GitHub takes 1 to {JOBS}: name other files, or fewer")
    if "GITHUB_OUTPUT" in os.environ:
        with open(os.environ["GITHUB_OUTPUT"], "a", encoding="utf-8") as out:
            print("matrix=" + json.dumps(jobs), file=out)


if __name__ == "__main__":
    test() if sys.argv[1:] == ["test"] else main(sys.argv[1:])
