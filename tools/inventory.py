"""Audit tracked physical inputs, Rust literals and catalogue provenance. Python 3.11+."""
import csv
import json
import subprocess
import sys
import tomllib
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def cells():
    for path in sorted((ROOT / "catalog").glob("**/*.meta.toml")):
        file = path.with_suffix("").with_suffix(".csv")
        meta = tomllib.loads(path.read_text(encoding="utf-8"))
        sources = {s["id"]: s for s in meta["sources"]}
        with file.open(encoding="utf-8", newline="") as stream:
            for i, row in enumerate(csv.DictReader(stream), 2):
                key = "|".join(row[k] for k in meta["key"])
                default = row.get("source") or meta.get("default_source")
                exceptions = [p for p in meta.get("provenance", []) if "*" in p["rows"] or key in p["rows"]]
                for field, value in row.items():
                    if not value or field == "source":
                        continue
                    refs = sorted({p["source"] for p in exceptions if field in p["fields"]} or {default})
                    yield dict(kind="catalog", file=file.relative_to(ROOT).as_posix(), row=i,
                               key=key, field=field, value=value, sources=refs,
                               methods=[sources[r]["method"] for r in refs])


def main():
    counts = Counter()
    unknown = []
    sys.stdout.reconfigure(encoding="utf-8")
    for crate, example in [("sim-components", "source_inventory"), ("sim-cli", "rust_literals")]:
        cmd = ["cargo", "run", "--locked", "--profile", "quick", "-p", crate, "--example", example]
        with subprocess.Popen(cmd, cwd=ROOT, stdout=subprocess.PIPE, text=True, encoding="utf-8") as audit:
            for line in audit.stdout:
                item = json.loads(line)
                counts[item["kind"]] += 1
                if item.get("class") == "unknown":
                    unknown.append(f'{item["file"]} {item["path"]}')
                sys.stdout.write(line)
        if audit.returncode:
            raise SystemExit(audit.returncode)
    for cell in cells():
        counts["catalog"] += 1
        print(json.dumps(cell, ensure_ascii=False))
    print(dict(counts), file=sys.stderr)
    if unknown:
        raise SystemExit("\n".join(unknown))


if __name__ == "__main__":
    main()
