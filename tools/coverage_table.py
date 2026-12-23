"""The lines and functions covered per crate, as a Markdown table, from `cargo llvm-cov report --json --summary-only`:
python tools/coverage_table.py coverage.json. The worst crate stands first."""

import json
import re
import sys


def table(report: dict) -> str:
    crates: dict[str, list[int]] = {}
    for file in report["data"][0]["files"]:
        found = re.search(r"crates[\\/]([^\\/]+)[\\/]", file["filename"])
        if not found:
            continue
        sums = crates.setdefault(found[1], [0] * 4)
        for i, kind in enumerate(("lines", "functions")):
            sums[2 * i] += file["summary"][kind]["covered"]
            sums[2 * i + 1] += file["summary"][kind]["count"]
    total = [sum(column) for column in zip(*crates.values())]
    share = lambda covered, count: f"{100 * covered / count:.1f} %" if count else "-"
    rows = sorted(crates.items(), key=lambda row: row[1][0] / max(row[1][1], 1)) + [("**all**", total)]
    out = ["| Crate | Lines | covered | Functions covered |", "| --- | ---: | ---: | ---: |"]
    out += [f"| {name} | {s[1]} | {share(s[0], s[1])} | {share(s[2], s[3])} |" for name, s in rows]
    return "\n".join(out)


if __name__ == "__main__":
    with open(sys.argv[1], encoding="utf-8") as file:
        print(table(json.load(file)))
