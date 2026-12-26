"""Cross-check every registered machine over the same moving cycle prefix.

Run with Python 3.11+, the matching kinematics_sim extension, numpy and FMPy.
Pass paths to the channel_trace example, sim-cli and the sim-fmi library.
"""
import argparse
import csv
import io
from pathlib import Path
import subprocess
import tempfile
import tomllib

from fmpy import extract, read_model_description
from fmpy.fmi2 import FMU2Slave
from fmpy.fmi3 import FMU3Slave
import numpy as np
import kinematics_sim as ks


def output(*args):
    return subprocess.check_output(args).decode("utf-8")


def compare(expected, actual, label, names):
    actual = np.asarray(actual, dtype=float)
    if actual.shape != expected.shape or not np.isfinite(actual).all():
        raise ValueError(f"{label} shape or nonfinite value {actual.shape}")
    # The CLI formats nine digits. Allow its rounding and 1e-12
    # absolute around zero, checking every cell rather than each peak.
    bad = np.argwhere(~np.isclose(expected, actual, rtol=1e-8, atol=1e-12))
    if len(bad):
        i, j = bad[0]
        raise ValueError(f"{label} sample {i + 1} {names[j]} {actual[i,j]} vs app {expected[i,j]}")


def exchange(path, folder, version, signals, step, count):
    md = read_model_description(str(path))
    exposed = sorted((v.valueReference, v.name, v.unit or "") for v in md.modelVariables
                     if v.causality in ("output", "independent"))
    if exposed != [(s["column"], s["id"], s["unit"]) for s in signals if s["column"] or version == 3]:
        raise ValueError(f"FMI {version} channel order, name or unit")
    cycle = next(v.valueReference for v in md.modelVariables if v.name == "command.cycle")
    refs = [s["column"] for s in signals[1:]]
    slave = FMU2Slave if version == 2 else FMU3Slave
    root = extract(str(path), unzipdir=str(folder))
    sim = slave(guid=md.guid, unzipDirectory=root, modelIdentifier=md.coSimulation.modelIdentifier, instanceName="trace")
    sim.instantiate()
    try:
        if version == 2:
            sim.setupExperiment(startTime=0.)
            sim.enterInitializationMode()
        else:
            sim.enterInitializationMode(startTime=0.)
        sim.exitInitializationMode()
        sim.setBoolean([cycle], [True])
        rows = []
        for i in range(count):
            sim.doStep(i * step, step)
            values = sim.getReal(refs) if version == 2 else sim.getFloat64(refs)
            rows.append([(i + 1) * step, *values])
        sim.terminate()
        return rows
    finally:
        sim.freeInstance()


def check(args, name, folder):
    app = tomllib.loads(output(args.app, name))
    expected = np.asarray(app.pop("samples"), dtype=float)
    if not np.isfinite(expected).all() or len(expected) != 16:
        raise ValueError("app samples")
    channels = folder / "channels.toml"
    every, step = app["stride"], app["period_s"]
    stop = step * len(expected)
    data = output(args.cli, "run", name, "--cycle", "--time", str(stop),
                  "--every", str(every), "--channels", channels)
    if tomllib.loads(channels.read_text(encoding="utf-8")) != app:
        raise ValueError("CLI clock, config or signal contract")
    names = [s["id"] for s in app["signal"]]
    units = [s["unit"] for s in app["signal"]]
    header, *rows = csv.reader(io.StringIO(data))
    if header != [f"{n}[{u}]" for n, u in zip(names, units, strict=True)]:
        raise ValueError("CLI header")
    cfg = ks.Config(name)
    signals = ks.signals(cfg)
    py = ks.run(cfg, cycle=True, time=stop, every=every)
    if list(py) != names or list(signals["unit"]) != units or list(signals["id"]) != names:
        raise ValueError("Python channels")
    for label, series in [("CLI", np.asarray(rows, dtype=float)), ("Python", np.column_stack(list(py.values())))]:
        if len(series) != len(expected) + 1 or series[0, 0] != 0. or not np.isfinite(series[0]).all():
            raise ValueError(f"{label} initial sample")
        compare(expected, series[1:], label, names)
    for version in (2, 3):
        path = folder / f"model{version}.fmu"
        output(args.cli, "fmu", name, "--binary", args.library, "--fmi", str(version), "--out", path)
        rows = exchange(path, folder / f"v{version}", version, app["signal"], step, len(expected))
        compare(expected, rows, f"FMI {version}", names)
    return len(names)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("app", "cli", "library"):
        parser.add_argument(key, type=Path)
    args = parser.parse_args()
    machines = [m["id"] for m in ks.machines()]
    if not machines or len(set(machines)) != len(machines):
        raise SystemExit("empty or duplicate registry")
    failures = []
    total = 0
    for name in machines:
        try:
            with tempfile.TemporaryDirectory() as work:
                n = check(args, name, Path(work))
                total += n
                print(f"{name} {n} channels OK", flush=True)
        except Exception as e:
            failures.append(name)
            print(f"{name} {e!r}", flush=True)
    if failures:
        raise SystemExit(f"Failures {failures}")
    print(f"{len(machines)} machines, {total} channels, 16 samples each, app / CLI / Python / FMI 2 and 3")


if __name__ == "__main__":
    main()
