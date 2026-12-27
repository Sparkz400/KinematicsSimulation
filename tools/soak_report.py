"""Summarise tools/soak.ps1. Match the same machines across full, warm rounds.

The graphics driver can pool memory. Growth in the same scene is a reason to
investigate ownership, never proof that an allocation is unreachable.
"""
import argparse
import csv
import json
import math
from pathlib import Path
from statistics import median


def read_run(folder, rounds, machines):
    trace = (folder / "renderer.log").read_text(encoding="utf-8").splitlines()
    if not any("test result: ok. 1 passed" in line for line in trace):
        raise ValueError("renderer did not finish")
    rows = list(csv.DictReader(line for line in trace if line.startswith("soak,")))
    with (folder / "memory.csv").open(encoding="ascii") as f:
        samples = [{key: int(n) for key, n in row.items()} for row in csv.DictReader(f)]
    return summarize(rows, samples, rounds, machines)


def summarize(rows, samples, rounds, machines):
    if rounds < 3 or machines < 1 or len(rows) != rounds * machines or not samples:
        raise ValueError("need a warm-up round and at least two complete measured rounds")
    if any(b["elapsed_ms"] <= a["elapsed_ms"] for a, b in zip(samples, samples[1:])):
        raise ValueError("memory sample clock")
    if any(v < 0 for sample in samples for v in sample.values()):
        raise ValueError("negative process counter")
    # Keep real sampling times. The renderer and sampler start separately.
    # A jump on a machine switch cannot be assigned to either scene.
    growth = [dict(begin_ms=a["elapsed_ms"], end_ms=b["elapsed_ms"],
                   private_bytes=b["private_bytes"]-a["private_bytes"],
                   working_bytes=b["working_bytes"]-a["working_bytes"])
              for a, b in zip(samples, samples[1:]) if b["private_bytes"] > a["private_bytes"]]
    order = [r["machine"] for r in rows[:machines]]
    if len(set(order)) != machines:
        raise ValueError("duplicate machine")
    end = 0
    warm = []
    counters = ["meshes", "images", "materials"]
    if "cache_items" in rows[0] or "cache_bytes" in rows[0]:
        counters += ["cache_items", "cache_bytes"]
        if any(int(r["cache_bytes"]) > 64 * 1024**2 or int(r["cache_items"]) > 256 for r in rows):
            raise ValueError("renderer cache exceeded retention budget")
    # Used and reserved apart: driver blocks that stay behind raise the second alone, a leak raises both.
    counters += [k for k in ("entities", "card_used", "card_reserved") if k in rows[0]]
    for i, row in enumerate(rows):
        if int(row["round"]) != 1 + i // machines or row["machine"] != order[i % machines]:
            raise ValueError("machine order or round changed")
        if row["analysis"] not in ("true", "false") or any(int(row[k]) < 0 for k in counters):
            raise ValueError("invalid analysis state or resource counter")
        if not math.isfinite(float(row["load_ms"])) or float(row["load_ms"]) < 0:
            raise ValueError("invalid load time")
        times = [float(row[key]) for key in ("median_ms", "p95_ms", "p99_ms", "max_ms")]
        if not all(math.isfinite(x) and x >= 0 for x in times) or times != sorted(times):
            raise ValueError("invalid frame times")
        begin, end = end, round(float(row["elapsed_s"]) * 1000)
        if end <= begin or int(row["frames"]) < 1 or int(row["samples"]) < 1:
            raise ValueError("invalid scene interval")
        # Ignore loading transients and avoid the next scene. The sample
        # clock starts before the test binary, so cut off at the earlier end.
        window = [s for s in samples if (begin + end) / 2 < s["elapsed_ms"] <= end]
        if not window:
            raise ValueError("no second-half process samples. Reduce -SampleSeconds")
        if i >= machines:
            warm.append({**{k: int(row[k]) for k in counters},
                         **{k: median(s[k] for s in window)
                            for k in ("private_bytes", "working_bytes", "handles", "threads")}})
    changes = {name: {k: last[k] - first[k] for k in first}
               for name, first, last in zip(order, warm[:machines], warm[-machines:], strict=True)}
    # Repeated rises for the same machine and counter merit a longer
    # run. A single warm interval cannot establish a trend.
    trends = {}
    if rounds >= 4:
        for i, name in enumerate(order):
            observations = warm[i::machines]
            trends[name] = [k for k in observations[0]
                            if all(a[k] < b[k] for a, b in zip(observations, observations[1:]))]
    return {
        "rising_each_warm_round": trends,
        "elapsed_s": end / 1000, "frames": sum(int(r["frames"]) for r in rows),
        "rounds": rounds, "machines": machines,
        "analysis_incomplete": [[int(r["round"]), r["machine"]] for r in rows if r["analysis"] != "true"],
        "peak": {k: max(s[k] for s in samples) for k in samples[0]},
        "per_round": [
            {"round": 1 + i // machines,
             **{k: median(float(r[k]) for r in rows[i:i + machines])
                for k in ("load_ms", "median_ms", "p95_ms", "p99_ms")},
             "max_ms": max(float(r["max_ms"]) for r in rows[i:i + machines])}
            for i in range(0, len(rows), machines)],
        "largest_private_growth": sorted(growth, key=lambda x: -x["private_bytes"])[:5],
        "warm_round_medians": [
            {k: median(s[k] for s in warm[i:i + machines]) for k in warm[0]}
            for i in range(0, len(warm), machines)],
        "median_paired_change": {k: median(v[k] for v in changes.values()) for k in warm[0]},
        "paired_changes": changes,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--rounds", type=int, default=4)
    parser.add_argument("--machines", type=int, default=37)
    args = parser.parse_args()
    print(json.dumps(read_run(args.folder, args.rounds, args.machines), indent=2, allow_nan=False))
