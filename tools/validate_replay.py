"""Independent check of sim-cli replay overlays. Standard library, Python >= 3.11.

Run against a dataset with a validation.toml protocol. Does not fit parameters.
All residuals are predicted minus measured. Rows receive equal weight.
"""
import argparse
import csv
import hashlib
import json
import math
import statistics
import subprocess
import tempfile
import tomllib
from pathlib import Path


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def statistics_of(rows):
    if not rows:
        raise ValueError("empty validation interval")
    t, y, p = zip(*rows)
    if not all(map(math.isfinite, (*t, *y, *p))) or any(b <= a for a, b in zip(t, t[1:])):
        raise ValueError("invalid measurement or time base")
    e = [b - a for a, b in zip(y, p)]
    peak = max(map(abs, y))
    i = max(range(len(e)), key=lambda j: abs(e[j]))
    rms = math.sqrt(statistics.fmean(v * v for v in e))
    return dict(n=len(t), interval_s=[t[0], t[-1]], mean_measured=statistics.fmean(y),
                mean_model=statistics.fmean(p), bias=statistics.fmean(e), measured_peak=peak,
                rms=rms, max_abs=abs(e[i]), signed_at_max=e[i], peak_time_s=t[i],
                rms_over_peak=rms / peak if peak else None,
                max_over_peak=abs(e[i]) / peak if peak else None)


def source_statistics(path, period, protocol):
    """Check acquisition before any trimming, time shifts or interpolation."""
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.reader(stream)
        header = next(reader, [])
        if not header or header != protocol["source_columns"] or len(set(header)) != len(header):
            raise ValueError(f"{path.name} unexpected source columns or units")
        rows = [list(map(float, r)) for r in reader]
    if len(rows) < 2 or any(len(r) != len(header) or not all(map(math.isfinite, r)) for r in rows):
        raise ValueError("incomplete or non-finite source")
    t = [r[0] for r in rows]
    dt = [b - a for a, b in zip(t, t[1:])]
    limit = protocol["max_source_period_error_s"]
    # Allow for binary subtraction of two clock readings printed in decimal.
    rounding = 2 * math.ulp(max(map(abs, t)))
    if (not math.isfinite(period) or period <= 0 or not math.isfinite(limit) or limit < 0
            or min(dt) <= 0 or max(abs(d - period) for d in dt) > limit + rounding):
        raise ValueError(f"{path.name} invalid source clock or sampling gap")
    count = protocol["tail_samples"]
    if not isinstance(count, int) or not 0 < count <= len(rows):
        raise ValueError("invalid tail length")
    tail = {}
    for key, values in zip(header[1:], list(zip(*rows[-count:]))[1:]):
        tail[key] = dict(mean=statistics.fmean(values), minimum=min(values), maximum=max(values))
    return dict(n=len(t), interval_s=[t[0], t[-1]], period_range_s=[min(dt), max(dt)],
                elapsed_minus_nominal_s=t[-1] - t[0] - (len(t) - 1) * period,
                tail_interval_s=[t[-count], t[-1]], tail=tail)


def evaluate(path, period, protocol, case, plot=None):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.reader(stream)
        header = next(reader, [])
        if not header or len(set(header)) != len(header) or header[0] != "time":
            raise ValueError("invalid overlay header")
        rows = [list(map(float, r)) for r in reader]
    if len(rows) < 2 or any(len(r) != len(header) or not all(map(math.isfinite, r)) for r in rows):
        raise ValueError("incomplete or non-finite overlay")
    dt = [b[0] - a[0] for a, b in zip(rows, rows[1:])]
    if not math.isfinite(period) or period <= 0 or min(dt) <= 0:
        raise ValueError("invalid time base")
    # Explicit acquisition protocol, separate from the model's integration step.
    tolerance = protocol["max_period_error_s"]
    if not math.isfinite(tolerance) or tolerance < 0 or max(abs(d - period) for d in dt) > tolerance:
        raise ValueError(f"{case['file']} sampling gap or timing outside protocol")
    channels = {}
    fingerprint = hashlib.sha256()
    measured = [i for i, key in enumerate(header) if key.endswith("_measured")]
    # Ignore clocks, names and the calculated columns. A renamed or shifted
    # recording does not become an independent experiment.
    for column in sorted(tuple(r[i] for r in rows) for i in measured):
        fingerprint.update(repr(tuple(v or 0.0 for v in column)).encode("ascii"))
    for i, name in enumerate(header):
        if not name.endswith("_measured"):
            continue
        key = name.removesuffix("_measured")
        j = header.index(key + "_simulated")
        signal = key.split(".")[-1]
        unit = protocol["units"][signal]
        data = [(r[0], r[i], r[j]) for r in rows]
        intervals = {"full": data}
        if "window_s" in case:
            a, b = case["window_s"]
            if not rows[0][0] <= a < b <= rows[-1][0]:
                raise ValueError("requested interval outside recording")
            intervals["window"] = [r for r in data if a <= r[0] <= b]
        # Count samples from the end. Do not silently classify a tail as standstill.
        count = protocol["tail_samples"]
        if not 0 < count <= len(rows):
            raise ValueError("invalid tail length")
        intervals["tail"] = data[-count:]
        windows = {label: statistics_of(samples) for label, samples in intervals.items()}
        if plot is not None:
            for label, samples in intervals.items():
                plot(i, key, unit, label, samples, windows[label])
        channels[key] = dict(unit=unit, windows=windows)
    if not channels or 2 * len(channels) + 1 != len(header):
        raise ValueError("unpaired channels")
    return dict(period_range_s=[min(dt), max(dt)], channels=channels,
                measured_sha256=fingerprint.hexdigest())


def run(directory, cli, plots=None, lang="en"):
    metadata = directory / "dataset.toml"
    protocol = directory / "validation.toml"
    data, plan = [tomllib.loads(f.read_text(encoding="utf-8")) for f in (metadata, protocol)]
    machine = data["machine"]
    if plan["version"] != 1:
        raise ValueError("unsupported protocol version")
    mapped = [r for r in data["recording"] if "map" in r]
    records = {r["file"]: r for r in mapped}
    cases = [c["file"] for c in plan["case"]]
    if not cases or len(records) != len(mapped) or len(records) != len(cases) or set(records) != set(cases):
        raise ValueError("each mapped recording needs exactly one explicit role")
    if any(c["role"] not in ("fit", "selection", "check") for c in plan["case"]):
        raise ValueError("unknown recording role")

    def source(name):
        p = (directory / name).resolve()
        if not p.is_relative_to(directory.resolve()):
            raise ValueError("file outside dataset")
        return p

    config = source(machine["config"])
    result = dict(dataset=data["dataset"], machine=machine, protocol=plan,
                  sha256={p.name: digest(p) for p in (metadata, protocol, config, cli)}, results=[])
    seen, seen_channels = set(), set()
    with tempfile.TemporaryDirectory() as work:
        for index, case in enumerate(plan["case"]):
            name = case["file"]
            rec = records[name]
            raw, mapping = source(name), source(rec["map"])
            fingerprint = digest(raw)
            if fingerprint in seen:
                raise ValueError(f"reused recording {name}")
            seen.add(fingerprint)
            result["sha256"].update({name: fingerprint, rec["map"]: digest(mapping)})
            acquisition = source_statistics(raw, rec["sample_time_s"], plan)
            overlay = Path(work) / f"{index}.csv"
            cmd = [cli, "replay", machine["simulator"], "--config", config, "--map", mapping,
                   "--trace", raw, "--out", overlay]
            subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
            def plot(column, key, unit, label, rows, stats):
                from replay_plot import figure
                captions = {"full": "Gesamte Fahrt", "tail": "Letzter Abschnitt", "window": "Zeitfenster"}
                caption = captions[label] if lang == "de" else label.capitalize()
                title = f"{Path(name).stem} · {caption}"
                svg = figure(title, key, unit, rows, stats, lang)
                target = Path(work) / f"case-{index + 1}-column-{column}-{label}.svg"
                target.write_text(svg, encoding="utf-8")

            measurement = evaluate(overlay, rec["sample_time_s"], plan, case, plot if plots else None)
            fingerprint = measurement["measured_sha256"]
            if fingerprint in seen_channels:
                raise ValueError(f"duplicate measured channels in {name}")
            seen_channels.add(fingerprint)
            result["results"].append(dict(file=name, role=case["role"], recording=rec, source=acquisition,
                                          map=tomllib.loads(mapping.read_text(encoding="utf-8")), **measurement))
        if plots:
            # Nothing is published until the complete protocol has passed.
            plots.mkdir(parents=True, exist_ok=False)
            for svg in Path(work).glob("*.svg"):
                (plots / svg.name).write_bytes(svg.read_bytes())
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("--cli", type=Path, required=True)
    parser.add_argument("--plots", type=Path, help="write each validated interval as SVG in a new directory")
    parser.add_argument("--lang", choices=["en", "de"], default="en", help="language of the SVG plots")
    args = parser.parse_args()
    print(json.dumps(run(args.dataset, args.cli.resolve(), args.plots, args.lang), indent=2, allow_nan=False))
