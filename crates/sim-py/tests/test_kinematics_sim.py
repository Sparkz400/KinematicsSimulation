"""The Python module against the command line it mirrors: same machines, same numbers."""

import csv
import io
import math
import os
import re
import subprocess
import sys
import threading
import time
import zipfile
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
import pytest

import kinematics_sim as ks

# The tests name no machine (a rule of the architecture test): the first and the last of the registry.
FIRST, LAST = ks.machines()[0]["id"], ks.machines()[-1]["id"]
ROOT = Path(__file__).resolve().parents[3]
CLI = Path(os.environ.get("CARGO_TARGET_DIR", ROOT / "target")) / "release" / ("sim-cli.exe" if os.name == "nt" else "sim-cli")


def cli(*args: str) -> list[dict[str, str]]:
    if not CLI.exists():
        pytest.skip("build sim-cli first: cargo build -p sim-cli --release")
    # The CLI writes UTF-8 even when the Windows locale would read m/s² as two characters after s.
    out = subprocess.run([str(CLI), *args], capture_output=True, encoding="utf-8")
    # 1: it ran, and a row fails.
    assert out.returncode in (0, 1), out.stderr
    return list(csv.DictReader(io.StringIO(out.stdout)))


def test_machines_lists_the_registry():
    assert len(ks.machines()) >= 2 and len({m["id"] for m in ks.machines()}) == len(ks.machines())
    assert all(m["name"] for m in ks.machines("de"))
    with pytest.raises(ValueError):
        ks.machines("fr")


def test_config_get_set_and_refusals():
    cfg = ks.Config(FIRST)
    assert cfg.machine == FIRST
    dt = cfg["sim.dt_s"]
    assert isinstance(dt, float) and dt > 0
    cfg["sim.dt_s"] = dt
    cfg.set(f"sim.dt_s = {dt!r}")
    effect = next(k for k, v in cfg.leaves().items() if k.startswith("effects.") and isinstance(v, bool))
    other = cfg.copy()
    other[effect] = not cfg[effect]
    assert other[effect] != cfg[effect]
    # A misspelt key is refused by name, as in a config file.
    with pytest.raises(ValueError, match="no_such"):
        cfg.set("sim.no_such_key = 1")
    with pytest.raises(KeyError):
        cfg["sim.no_such_key_either"]
    with pytest.raises(KeyError):
        ks.Config("no-such-machine")
    # TOML round trip.
    again = ks.Config(FIRST, text=cfg.to_toml())
    assert again.leaves() == cfg.leaves()


def test_one_key_assigned_again_and_again_ends_at_the_last_value():
    # Each assignment replaces the earlier one of its key (the config keeps no list that grows with every one): after
    # 300 the value is the last, and another key set in between is kept.
    cfg = ks.Config(FIRST)
    dt = cfg["sim.dt_s"]
    effect = next(k for k, v in cfg.leaves().items() if k.startswith("effects.") and isinstance(v, bool))
    cfg[effect] = not cfg[effect]
    for k in range(300):
        cfg["sim.dt_s"] = dt * (1 + (k % 2))
    cfg["sim.dt_s"] = dt
    assert cfg["sim.dt_s"] == dt
    assert cfg[effect] != ks.Config(FIRST)[effect]


def test_parts_set_one_after_the_other_come_in_as_with_the_cli():
    sets = ['parts.motor = "1FK2104-5AK"', 'parts.motor_supply = "230v"']
    rows = cli("analyze", FIRST, *[a for s in sets for a in ("--set", s)])
    for order in (sets, sets[::-1]):
        cfg = ks.Config(FIRST)
        for assignment in order:
            cfg.set(assignment)
        result = ks.analyze(cfg)
        for column in ("peak_torque_nm", "rms_torque_nm", "dc_link_peak_voltage_v"):
            np.testing.assert_allclose(result[column], [float(r[column]) for r in rows], rtol=1e-4, err_msg=f"{order}: {column}")


def test_a_value_set_with_a_part_stays_on_top_in_either_order_as_with_the_cli():
    # sim-cli brings the named parts in first and applies every --set on top, whatever the order on the line.
    part, values = 'parts.motor = "1FK2104-5AK"', ["motor.rotor_inertia_kgm2 = 5e-4", "drive.velocity_kp_nm_s_rad = 0.5"]
    rows = cli("analyze", FIRST, "--motor", "1FK2104-5AK", *[a for v in values for a in ("--set", v)])
    for order in ([part, *values], [*values, part]):
        cfg = ks.Config(FIRST)
        for assignment in order:
            cfg.set(assignment)
        assert cfg["motor.rotor_inertia_kgm2"] == 5e-4
        result = ks.analyze(cfg)
        np.testing.assert_allclose(result["peak_torque_nm"], [float(r["peak_torque_nm"]) for r in rows], rtol=1e-4, err_msg=str(order))


def test_numpy_scalars_keep_their_type():
    cfg = ks.Config(FIRST)
    leaves = cfg.leaves()
    integer = next(k for k, v in leaves.items() if type(v) is int)
    flag = next(k for k, v in leaves.items() if type(v) is bool)
    cfg[integer] = np.int64(2)
    assert cfg[integer] == 2 and type(cfg[integer]) is int
    cfg[flag] = np.False_
    assert cfg[flag] is False
    cfg["sim.dt_s"] = np.float64(cfg["sim.dt_s"])
    # A bool is not a number: refused on a float key, not stored as 1.0.
    with pytest.raises(ValueError):
        cfg["sim.dt_s"] = np.True_


def test_config_from_file(tmp_path):
    path = tmp_path / "c.toml"
    path.write_text(ks.Config(LAST).to_toml(), encoding="utf-8")
    assert ks.Config(LAST, path=path)["sim.dt_s"] == ks.Config(LAST)["sim.dt_s"]


def test_run_returns_numpy_arrays_like_the_cli():
    cfg = ks.Config(FIRST)
    data = ks.run(cfg, cycle=True, time=0.5, every=16)
    names = ks.signals(cfg)["id"]
    assert list(data) == names and names[0] == "time"
    assert all(isinstance(v, np.ndarray) and v.dtype == np.float64 for v in data.values())
    rows = cli("run", FIRST, "--cycle", "--time", "0.5", "--every", "16")
    assert len(rows) == len(data["time"])
    columns = [f"{name}[{unit}]" for name, unit in zip(names, ks.signals(cfg)["unit"], strict=True)]
    assert list(rows[0]) == columns
    for name, column in zip(names, columns, strict=True):
        expected = np.array([float(r[column]) for r in rows])
        assert np.isfinite(expected).all() and np.isfinite(data[name]).all(), name
        np.testing.assert_allclose(data[name], expected, rtol=1e-8, atol=1e-12, err_msg=name)


def test_run_motion_arguments():
    cfg = ks.Config(FIRST)
    with pytest.raises(ValueError):
        ks.run(cfg, cycle=True, move_to=[0.1, 0.1])
    with pytest.raises(ValueError):
        ks.run(cfg, path="this is not a path")
    # A path file's error is said as the CLI says it: the line and the translated message with the word in it.
    with pytest.raises(ValueError) as refused:
        ks.run(cfg, path="line,0.1,0.2\nbogus 1 2\n")
    assert str(refused.value) == (
        "path: line 2: This word or line of the program is not read (see docs/user-guide.md for what is): bogus 1 2"
    )
    with pytest.raises(ValueError) as refused:
        ks.run(cfg, path="G1 Q5\n", path_file="p.nc")
    assert str(refused.value) == (
        "path: line 1: This word or line of the program is not read (see docs/user-guide.md for what is): Q5"
    )
    data = ks.run(cfg, disable_at=0.1, time=0.2)
    assert len(data["time"]) > 1
    # Refusals are ValueError, as the CLI refuses them.
    for bad in ({"disable_at": float("nan")}, {"disable_at": -1.0}, {"disable_at": float("inf")}, {"every": -1}, {"every": 0}):
        with pytest.raises(ValueError):
            ks.run(cfg, time=0.1, **bad)


def test_analyze_matches_the_cli():
    cfg = ks.Config(FIRST)
    result = ks.analyze(cfg, points=True)
    rows = cli("analyze", FIRST)
    assert result["motor"] == [r["motor"] for r in rows]
    np.testing.assert_allclose(result["peak_torque_nm"], [float(r["peak_torque_nm"]) for r in rows], rtol=1e-5)
    np.testing.assert_allclose(result["rms_torque_nm"], [float(r["rms_torque_nm"]) for r in rows], rtol=1e-5)
    assert all(p.ndim == 2 and p.shape[1] == 2 for p in result["points"])
    pd = pytest.importorskip("pandas")
    frame = pd.DataFrame({k: v for k, v in result.items() if k != "points"})
    assert len(frame) == len(rows)


@pytest.mark.slow
def test_verdicts_and_bands_match_the_cli():
    cfg = ks.Config(FIRST)
    plain = ks.verdicts(cfg)
    rows = cli("verdicts", FIRST)
    assert plain["check"] == [r["check"] for r in rows]
    assert [("ok" if ok else "FAIL") for ok in plain["ok"]] == [r["result"] for r in rows]
    banded = ks.verdicts(cfg, bands=True)
    # A check only a bound brings up (the braking resistor, once the DC link is full) has no value of the config as it is.
    here = banded["nominal"]
    low, value, high = (banded[key] for key in ("low", "value", "high"))
    assert np.array_equal(np.isnan(value), ~here) and list(np.array(banded["check"])[here]) == plain["check"]
    assert np.all(low[here] <= value[here] + 1e-12) and np.all(value[here] <= high[here] + 1e-12)
    assert np.all(low <= high)
    with pytest.raises(ValueError):
        ks.verdicts(cfg, samples=3)


def test_a_pass_by_less_than_its_numerical_error_is_undecided():
    cfg = ks.Config(FIRST)
    checked = ks.verdicts(cfg, numerics=True)
    assert "undecided" not in ks.verdicts(cfg)
    assert np.all(np.array(checked["numerical_error"]) >= 0) and not any(checked["undecided"])
    settling = checked["value"][checked["check"].index("settling")]
    cfg["ratings.settling_tolerance_m"] = 1.0005 * float(settling)
    study = ks.numerics(cfg)
    row = study["figure"].index("settling")
    assert study["ok"][row] and study["undecided"][row]
    assert {"rms_torque_nm", "path_error_peak_m", "winding_rise_k"} <= set(study["figure"])


def test_a_heavier_payload_raises_the_torque():
    light, heavy = ks.Config(FIRST), ks.Config(FIRST)
    key = next(k for k in light.leaves() if k.endswith("payload_kg"))
    heavy[key] = light[key] * 3 + 1
    assert ks.analyze(heavy)["rms_torque_nm"].max() > ks.analyze(light)["rms_torque_nm"].max()


@pytest.mark.slow
def test_sizing_ranks_passing_motors_first():
    found = ks.sizing(ks.Config(LAST))
    assert len(found["motor"]) > 0
    passes = list(found["passes"])
    assert passes == sorted(passes, reverse=True)


def test_search_parts_tries_every_part_of_a_kind():
    # Every machine has a motor a brake can sit on.
    found = ks.search_parts(ks.Config(LAST), "brake")
    assert {len(c) for c in found.values()} == {22} and set(found["maker"]) == {"mayr"}
    passes = list(found["passes"])
    assert passes == sorted(passes, reverse=True)
    with pytest.raises(ValueError):
        ks.search_parts(ks.Config(LAST), "wheel")


@pytest.mark.slow
def test_sizing_gives_the_wide_table_and_ranks_by_energy():
    # The columns of `sim-cli search`: figures per candidate, one utilisation column per check, and the front.
    found = ks.sizing(ks.Config(LAST), series="1FK2104", drives="neighbours", rank_by="energy")
    for column in ["rank", "front", "energy_j", "thermal_utilisation", "inertia_ratio", "estimated", "u_motor-peak"]:
        assert len(found[column]) == len(found["motor"]), column
    passing = [e for e, ok in zip(found["energy_j"], found["passes"]) if ok]
    assert passing == sorted(passing)


def test_calls_release_the_gil():
    cfg = ks.Config(LAST)
    results = []
    threads = [threading.Thread(target=lambda: results.append(ks.analyze(cfg)["peak_torque_nm"])) for _ in range(2)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    np.testing.assert_array_equal(results[0], results[1])


def test_a_machine_file_runs_as_with_the_cli():
    # The first machine file of machines/, as `sim-cli --machine-file` takes it.
    path = sorted((ROOT / "machines").glob("*.toml"))[0]
    cfg = ks.Config(machine_file=path)
    data = ks.run(cfg, cycle=True, time=0.2, every=16)
    rows = cli("run", "--machine-file", str(path), "--cycle", "--time", "0.2", "--every", "16")
    column = list(rows[0])[5]
    np.testing.assert_allclose(data[column.split("[")[0]], [float(r[column]) for r in rows], rtol=1e-8, atol=1e-12)
    with pytest.raises(ValueError):
        ks.Config(FIRST, machine_file=path)
    with pytest.raises(ValueError):
        ks.Config()


def test_a_machine_file_with_an_error_names_its_line(tmp_path):
    bad = tmp_path / "bad.toml"
    bad.write_text("this is = not a machine\n", encoding="utf-8")
    with pytest.raises(ValueError, match="bad.toml"):
        ks.Config(machine_file=bad)


def test_an_integer_beyond_64_bits_is_an_overflow_not_a_float():
    cfg = ks.Config(FIRST)
    integer = next(k for k, v in cfg.leaves().items() if type(v) is int)
    before = cfg[integer]
    # 2**63 is one more than the largest 64-bit integer, 9223372036854775807; before, it became 9.223372036854776e18.
    for big in (2**63, -(2**63) - 1, np.uint64(2**63)):
        with pytest.raises(OverflowError):
            cfg[integer] = big
    assert cfg[integer] == before and type(cfg[integer]) is int


def test_a_run_too_long_to_finish_or_to_hold_is_refused():
    cfg = ks.Config(FIRST)
    dt = cfg["sim.dt_s"]
    # 1e12 s are 1e12 / dt base steps, far beyond the 1e8 allowed: refused at once instead of running for ever.
    with pytest.raises(ValueError, match="base steps"):
        ks.run(cfg, time=1e12)
    # 1e8 * dt seconds sampled every step: 1e8 rows of every signal, far beyond 2.5e8 values.
    with pytest.raises(ValueError, match="values"):
        ks.run(cfg, time=1e8 * dt, every=1)


def test_sweep_matches_the_cli():
    cfg = ks.Config(FIRST)
    result = ks.sweep(cfg, from_hz=10.0, to_hz=200.0, count=6)
    rows = cli("sweep", FIRST, "--from", "10", "--to", "200", "--count", "6")
    for column in ("frequency_hz", "gain_rad_s_per_nm", "phase_deg"):
        np.testing.assert_allclose(result[column], [float(r[column]) for r in rows], rtol=1e-3, atol=1e-3, err_msg=column)
    assert len(result["left_out_hz"]) == 0
    with pytest.raises(ValueError):
        ks.sweep(cfg, from_hz=0.0)


@pytest.mark.slow
def test_optimise_matches_the_cli():
    cfg = ks.Config(FIRST)
    result = ks.optimise(cfg, runs=3, nominal=True)
    rows = {r["setting"]: r for r in cli("optimise", FIRST, "--runs", "3", "--nominal")}
    before, after = result["cycle_s"]
    assert (round(before, 4), round(after, 4)) == (float(rows["cycle_s"]["before"]), float(rows["cycle_s"]["after"]))
    assert after <= before and result["robust"] is None
    for key in ("dwell_error_peak_m", "dwell_angle_error_peak_rad"):
        assert [float(f"{v:.3e}") for v in result[key]] == [float(rows[key][c]) for c in ("before", "after")], key
    shown = ("cycle_s", "dwell_error_peak_m", "dwell_angle_error_peak_rad")
    assert [s for s in result["changes"]["setting"]] == [s for s in rows if s not in shown]


@pytest.fixture(scope="module")
def trace(tmp_path_factory):
    """One pass of FIRST's cycle as the CLI writes it, with no payload and exact encoders (as the CLI's own fit test)."""
    path = tmp_path_factory.mktemp("trace") / "trace.csv"
    cli("run", FIRST, "--cycle", "--time", "6.2", "--out", str(path), *SETS)
    return path


SETS = ("--set", "effects.payload=false", "--set", "effects.encoder_resolution=false")


def test_fit_matches_the_cli(trace):
    cfg = ks.Config(FIRST)
    cfg["effects.payload"] = False
    cfg["effects.encoder_resolution"] = False
    result = ks.fit(cfg, trace_file=trace)
    rows = cli("fit", FIRST, "--trace", str(trace), *SETS)
    assert result["quantity"] == [r["quantity"] for r in rows] and result["of"] == [r["of"] for r in rows]
    np.testing.assert_allclose(result["fitted"], [float(r["fitted"]) for r in rows], rtol=1e-5)
    np.testing.assert_allclose(result["standard_error"], [float(r["standard_error"]) for r in rows], rtol=1e-2)
    assert result["advice"] and all(isinstance(a, str) for a in result["advice"])
    with pytest.raises(ValueError):
        ks.fit(cfg)
    with pytest.raises(ValueError):
        ks.fit(cfg, trace_file=trace.with_name("missing.csv"))


def test_identify_matches_the_cli(trace):
    cfg = ks.Config(FIRST)
    result = ks.identify(trace_file=trace, config=cfg)
    rows = cli("identify", FIRST, "--trace", str(trace))
    assert result["quantity"] == [r["quantity"] for r in rows]
    np.testing.assert_allclose(result["value"], [float(r["value"]) for r in rows], rtol=1e-5)
    assert len(result["overlay"]["time"]) > 0 and all(len(v) == len(result["overlay"]["time"]) for v in result["overlay"].values())
    with pytest.raises(ValueError):
        ks.identify(trace_file=trace)


def test_the_example_notebook_runs():
    nbformat = pytest.importorskip("nbformat")
    nbclient = pytest.importorskip("nbclient")
    pytest.importorskip("matplotlib")
    nb = nbformat.read(ROOT / "crates" / "sim-py" / "examples" / "parameter_sweep.ipynb", as_version=4)
    nbclient.NotebookClient(nb, timeout=900, kernel_name="python3").execute()
    assert not [o for c in nb.cells if c.cell_type == "code" for o in c.outputs if o.output_type == "error"]


def cli_run(*args: str) -> subprocess.CompletedProcess:
    """sim-cli as it is, for commands that may fail or write no CSV."""
    if not CLI.exists():
        pytest.skip("build sim-cli first: cargo build -p sim-cli --release")
    return subprocess.run([str(CLI), *args], capture_output=True, encoding="utf-8")


def floats(rows: list[dict[str, str]], column: str) -> list[float]:
    """A column of the CLI's CSV; an empty cell is NaN, as the module gives it."""
    return [float(r[column]) if r[column] != "" else float("nan") for r in rows]


def configured() -> "ks.Config":
    """FIRST as the trace fixture ran it: no payload, exact encoders."""
    cfg = ks.Config(FIRST)
    cfg["effects.payload"] = False
    cfg["effects.encoder_resolution"] = False
    return cfg


def test_step_matches_the_cli():
    cfg = ks.Config(FIRST)
    result = ks.step(cfg, size=0.002, time=0.2)
    rows = cli("step", FIRST, "--size", "0.002", "--time", "0.2")
    # The CLI prints the time with 6 decimals and the response with 10 digits.
    np.testing.assert_allclose(result["time_s"], floats(rows, "time_s"), atol=1e-6)
    np.testing.assert_allclose(result["response"], floats(rows, "response"), rtol=1e-8, atol=1e-15)
    assert np.all(result["setpoint"] == 0.002) and 0 < result["rise_time_s"] < 0.2
    with pytest.raises(ValueError):
        ks.step(cfg, axis_index=99)
    with pytest.raises(ValueError):
        ks.step(cfg, size=0.0)


def test_bode_matches_the_cli():
    result = ks.bode(ks.Config(FIRST), from_hz=5.0, to_hz=50.0, count=3)
    rows = cli("bode", FIRST, "--from", "5", "--to", "50", "--count", "3")
    np.testing.assert_allclose(result["frequency_hz"], floats(rows, "frequency_hz"), atol=1e-4)
    np.testing.assert_allclose(result["gain"], floats(rows, "gain"), rtol=1e-6)
    np.testing.assert_allclose(result["gain_db"], floats(rows, "gain_db"), atol=1e-3)
    np.testing.assert_allclose(result["phase_deg"], floats(rows, "phase_deg"), atol=1e-3)


def test_tuning_matches_the_cli():
    result = ks.tuning(ks.Config(FIRST))
    rows = cli("tuning", FIRST)
    assert result["axis"] == [r["axis"] for r in rows]
    # As many decimals as the CLI prints: half a unit of the last one apart at most.
    for column, places in (("rise_time_s", 5), ("overshoot", 4), ("settling_time_s", 5), ("bandwidth_hz", 3)):
        np.testing.assert_allclose(result[column], floats(rows, column), atol=0.51 * 10**-places, err_msg=column)


@pytest.mark.slow
def test_margins_match_the_cli():
    result = ks.margins(ks.Config(FIRST))
    rows = cli("margins", FIRST)
    assert result["run"] == [r["run"] for r in rows] and result["motor"] == [r["motor"] for r in rows]
    assert [("ok" if ok else "FAIL") for ok in result["ok"]] == [r["result"] for r in rows]
    for column, places in (("crossover_hz", 1), ("phase_margin_deg", 1), ("gain_margin_db", 2), ("peak_sensitivity", 3)):
        np.testing.assert_allclose(result[column], floats(rows, column), atol=0.51 * 10**-places, err_msg=column)


def test_modes_match_the_cli():
    result = ks.modes(ks.Config(FIRST), points=4)
    rows = cli("modes", FIRST, "--points", "4")
    assert list(result) == list(rows[0])
    for column in rows[0]:
        np.testing.assert_allclose(result[column], floats(rows, column), atol=1e-4, err_msg=column)
    with pytest.raises(ValueError):
        ks.modes(ks.Config(FIRST), points=1)


def test_accuracy_matches_the_cli():
    result = ks.accuracy(ks.Config(FIRST), points=2, repeats=2)
    rows = cli("accuracy", FIRST, "--points", "2", "--repeats", "2")
    assert result["axis"] == [r["axis"] for r in rows]
    # The CLI prints four decimals of the mantissa.
    for column in ("target", "mean_up", "mean_down"):
        np.testing.assert_allclose(result[column], floats(rows, column), rtol=1e-3, atol=1e-12, err_msg=column)
    assert len(result["summary"]["axis"]) == len(set(result["axis"]))
    assert result["tool_accuracy"] >= 0.0 and list(result["verdicts"]) == ["check", "value", "limit", "ok"]
    with pytest.raises(ValueError):
        ks.accuracy(ks.Config(FIRST), points=1)


def test_sensitivity_matches_the_cli():
    cfg = ks.Config(FIRST)
    group = next(k for k in cfg.leaves() if k.endswith("payload_kg")).split(".")[0]
    result = ks.sensitivity(cfg, groups=[group])
    rows = cli("sensitivity", FIRST, "--group", group)
    assert result["parameter"] == [r["parameter"] for r in rows] and len(rows) > 0
    np.testing.assert_allclose(result["low"], floats(rows, "low"))
    for side in ("low", "high"):
        for name in ("peak_torque", "rms_torque", "cycle_time"):
            column = f"{name}_{side}"
            np.testing.assert_allclose(result[column], floats(rows, column), atol=0.51e-4, err_msg=column)
        column = f"belt_tension_min_{side}_n"
        np.testing.assert_allclose(result[column], floats(rows, column), atol=0.0051, err_msg=column)



@pytest.mark.slow
def test_global_sensitivity_matches_the_cli():
    cfg = ks.Config(FIRST)
    result = ks.global_sensitivity(cfg, method="morris", samples=2, groups=["friction_x"], results=["rms-torque:a"])
    args = ("--method", "morris", "--samples", "2", "--group", "friction_x", "--result", "rms-torque:a")
    rows = cli("sensitivity", FIRST, *args)
    assert result["parameter"] == [r["parameter"] for r in rows] and len(rows) >= 3
    np.testing.assert_allclose(result["mu_star"], floats(rows, "mu_star"), rtol=1e-3)
    with pytest.raises(ValueError):
        ks.global_sensitivity(cfg, method="fast")

def test_replay_matches_the_cli(trace, tmp_path):
    result = ks.replay(configured(), trace_file=trace)
    overlay = tmp_path / "overlay.csv"
    rows = cli("replay", FIRST, "--trace", str(trace), "--out", str(overlay), *SETS)
    assert result["motor"] == [r["motor"] for r in rows]
    for column in ("torque_rms_nm", "torque_peak_nm", "following_error_rms_rad", "following_error_peak_rad"):
        np.testing.assert_allclose(result[column], floats(rows, column), rtol=1e-6, atol=1e-15, err_msg=column)
    written = list(csv.DictReader(overlay.open(encoding="utf-8")))
    assert list(result["overlay"]) == list(written[0])
    for column in written[0]:
        np.testing.assert_allclose(result["overlay"][column], floats(written, column), rtol=1e-8, atol=1e-15, err_msg=column)


def test_posterior_matches_the_cli(trace):
    """The same seed gives the same draws in both, and the friction the trace was written with lies in its range."""
    key, low, high = "friction_x.coulomb_n", 5.0, 40.0
    result = ks.posterior(configured(), trace_file=trace, parameters={key: (low, high)}, steps=16)
    rows = cli("posterior", FIRST, "--trace", str(trace), "--parameter", f"{key}={low}:{high}", "--steps", "16", *SETS)
    assert result["rows"]["parameter"] == [r["name"] for r in rows] == [key]
    for column in ("config", "low_5", "median", "high_95"):
        np.testing.assert_allclose(result["rows"][column], floats(rows, column), rtol=1e-6, err_msg=column)
    assert len(result["draws"][key]) == 16 * 8 and "results" not in result
    with pytest.raises(ValueError):
        ks.posterior(configured(), trace_file=trace, parameters={key: (high, low)}, steps=16)


def test_compare_matches_the_cli(tmp_path):
    cfg = ks.Config(FIRST)
    signals = ks.signals(cfg)
    signal, unit = signals["id"][5], signals["unit"][5]
    result = ks.compare(cfg, effect="payload", signals=[signal])
    differences = tmp_path / "differences.csv"
    rows = cli("compare", FIRST, "--effect", "payload", "--signal", signal, "--differences", str(differences))
    assert result["matched_samples"] == len(rows) == len(result["time"])
    assert result["matched_samples"] <= result["on_samples"] and result["off_samples"] > 0
    np.testing.assert_array_equal(result["time"], floats(rows, "time[s]"))
    for side in ("on", "off"):
        np.testing.assert_allclose(result[f"{signal}.{side}"], floats(rows, f"{signal}.{side}[{unit}]"), rtol=1e-8, atol=1e-15)
    written = list(csv.DictReader(differences.open(encoding="utf-8")))
    assert result["differences"]["signal"] == [r["signal"] for r in written]
    for column in ("peak_difference", "rms_difference"):
        np.testing.assert_allclose(result["differences"][column], floats(written, column), rtol=1e-6, atol=1e-15)
    with pytest.raises(KeyError):
        ks.compare(cfg, effect="payload", signals=["no.such.signal"])
    with pytest.raises(ValueError):
        ks.compare(cfg, effect="no_such_effect")


def test_report_matches_the_cli(tmp_path):
    mine, theirs = tmp_path / "python.html", tmp_path / "cli.html"
    passed = ks.report(ks.Config(FIRST), mine)
    done = cli_run("report", FIRST, "--out", str(theirs))
    assert done.returncode == 0, done.stderr
    # The same page, dated the same day.
    assert mine.read_text(encoding="utf-8") == theirs.read_text(encoding="utf-8")
    # True where no check failed: the CLI says "every check passes", or "no check fails, N not judged".
    assert passed == ("every check passes" in done.stderr or "no check fails" in done.stderr)
    pdf = tmp_path / "report.pdf"
    ks.report(ks.Config(FIRST), pdf, lang="de")
    assert pdf.read_bytes().startswith(b"%PDF")


def test_check_dataset_matches_the_cli(tmp_path):
    for folder in (ROOT / "datasets" / "example-synthetic-belt-axis", tmp_path):
        problems = ks.check_dataset(folder)
        done = cli_run("check-dataset", str(folder))
        # The CLI prints one line per problem, or one saying the folder is ready, and fails with problems.
        assert (done.returncode == 0) == (problems == []), done.stdout
        assert len(done.stdout.splitlines()) == max(len(problems), 1)
    assert ks.check_dataset(tmp_path), "an empty folder is no dataset"


def contents(fmu):
    """The files of an FMU, the second it was written taken out of its description."""
    with zipfile.ZipFile(fmu) as z:
        dated = rb'generationDateAndTime="[^"]*"'
        return {n: re.sub(dated, b"", z.read(n)) if n.endswith(".xml") else z.read(n) for n in z.namelist()}


def test_fmu_matches_the_cli(tmp_path):
    name = "sim_fmi.dll" if os.name == "nt" else "libsim_fmi.dylib" if sys.platform == "darwin" else "libsim_fmi.so"
    binary = CLI.with_name(name)
    if not binary.exists():
        pytest.skip("build the FMU binary first: cargo build -p sim-fmi --release")
    for fmi in (2, 3):
        mine, theirs = tmp_path / f"python-{fmi}.fmu", tmp_path / f"cli-{fmi}.fmu"
        ks.fmu(ks.Config(FIRST), mine, binaries=[binary], fmi=fmi)
        done = cli_run("fmu", FIRST, "--fmi", str(fmi), "--out", str(theirs))
        assert done.returncode == 0, done.stderr
        assert contents(mine) == contents(theirs), f"FMI {fmi}"
    with pytest.raises(ValueError):
        ks.fmu(ks.Config(FIRST), tmp_path / "none.fmu", binaries=[])
    shell = ROOT / "examples" / "shell.toml"
    ks.aas(ks.Config(FIRST), shell.read_text(encoding="utf-8"), tmp_path / "m.aasx", binaries=[binary])
    assert cli_run("aas", FIRST, "--shell", str(shell), "--out", str(tmp_path / "c.aasx")).returncode == 0
    mine, theirs = contents(tmp_path / "m.aasx"), contents(tmp_path / "c.aasx")
    assert mine["aasx/machine.aas.json"] == theirs["aasx/machine.aas.json"] and mine.keys() == theirs.keys()
    with pytest.raises(ValueError, match="shell.id"):
        ks.aas(ks.Config(FIRST), "[shell]", tmp_path / "m.aasx", binaries=[binary])
    with pytest.raises(ValueError):
        ks.fmu(ks.Config(FIRST), tmp_path / "four.fmu", binaries=[binary], fmi=4)


@pytest.mark.slow
def test_verdicts_at_the_worst_corner_match_the_cli():
    # As the CLI's own test: the first machine with one motor, from cold, so that the search stays short (the first
    # machine's took half an hour on CI, twice).
    machine = next(m["id"] for m in ks.machines() if len(set(ks.verdicts(ks.Config(m["id"]))["motor"]) - {None}) == 1)
    cfg = ks.Config(machine)
    cfg["effects.thermal_warm_start"] = False
    result = ks.verdicts(cfg, bands=True, worst=True)
    rows = cli("verdicts", machine, "--bands", "--worst", "--set", "effects.thermal_warm_start=false")
    assert result["check"] == [r["check"] for r in rows] and result["runs"] >= 1
    assert [("ok" if ok else "FAIL") for ok in result["worst_ok"]] == [r["worst_case"] for r in rows]
    assert [";".join(b) for b in result["at_high_bound"]] == [r["at_high_bound"] for r in rows]
    assert [";".join(b) for b in result["at_low_bound"]] == [r["at_low_bound"] for r in rows]
    for bad in ({"worst": True}, {"worst": True, "bands": True, "samples": 3}):
        with pytest.raises(ValueError):
            ks.verdicts(cfg, **bad)


@pytest.mark.slow
def test_sizing_of_one_motor_and_by_vendor_match_the_cli():
    # The first machine file of machines/ with two motors or more; its last motor sized on its own.
    files = sorted((ROOT / "machines").glob("*.toml"))
    path = next(p for p in files if len(ks.analyze(ks.Config(machine_file=p))["motor"]) > 1)
    cfg = ks.Config(machine_file=path)
    motor = ks.analyze(cfg)["motor"][-1]
    result = ks.sizing(cfg, motor_id=motor, series="1FK2104")
    rows = cli("search", "--machine-file", str(path), "--motor-id", motor, "--series", "1FK2104")
    assert result["motor"] == [r["motor"] for r in rows] and len(rows) > 0
    assert [("ok" if p else "FAIL") for p in result["passes"]] == [r["result"] for r in rows]
    np.testing.assert_allclose(result["peak_torque_nm"], floats(rows, "peak_torque_nm"), atol=0.51e-4)
    np.testing.assert_allclose(result["winding_rise_k"], floats(rows, "winding_rise_k"), atol=0.0051)
    with pytest.raises(ValueError):
        ks.sizing(cfg, motor_id=motor, axes=True)
    by_vendor = ks.sizing(ks.Config(LAST), vendor="siemens", series="1FK2104")
    rows = cli("search", LAST, "--vendor", "siemens", "--series", "1FK2104")
    assert by_vendor["supply"] == [r["supply"] for r in rows] and by_vendor["motor"] == [r["motor"] for r in rows]
    assert set(by_vendor["vendor"]) == {"siemens"}


def test_fit_and_identify_return_what_they_found_beside_the_fits_that_found_nothing(trace, tmp_path):
    # A pure inertia of 0.01 kg m2: gain 1 / (J 2 pi f), no dip and no peak, so no resonance and no two-mass model.
    flat = tmp_path / "inertia.csv"
    lines = "".join(f"{f!r},{1 / (0.01 * 2 * np.pi * f)!r},-90\n" for f in np.geomspace(5.0, 500.0, 8).tolist())
    flat.write_text("frequency_hz,gain_rad_s_per_nm,phase_deg\n" + lines, encoding="utf-8")
    result = ks.fit(configured(), trace_file=trace, sweep_file=flat)
    done = cli_run("fit", FIRST, "--trace", str(trace), "--sweep", str(flat), *SETS)
    # The CLI writes what the trace gave, then fails; the module returns the same rows and the failure.
    assert done.returncode != 0
    rows = list(csv.DictReader(io.StringIO(done.stdout)))
    assert len(rows) > 0 and result["quantity"] == [r["quantity"] for r in rows]
    assert len(result["errors"]) == 1 and result["errors"][0] in done.stderr
    found = ks.identify(trace_file=trace, config=ks.Config(FIRST), sweep_file=flat)
    done = cli_run("identify", FIRST, "--trace", str(trace), "--sweep", str(flat))
    assert done.returncode != 0
    assert found["quantity"] == [r["quantity"] for r in csv.DictReader(io.StringIO(done.stdout))]
    assert len(found["errors"]) == 1 and found["errors"][0] in done.stderr
    assert ks.fit(configured(), trace_file=trace)["errors"] == []


def test_a_job_counts_a_call_and_returns_what_the_plain_call_does():
    cfg = ks.Config(FIRST)
    job = ks.Job()
    assert (job.done, job.total, job.cancelled) == (0, 0, False)
    counted = job.run(lambda: ks.verdicts(cfg, bands=True, samples=4))
    plain = ks.verdicts(cfg, bands=True, samples=4)
    assert np.array_equal(counted["value"], plain["value"], equal_nan=True)
    assert np.array_equal(counted["high"], plain["high"])
    assert job.total > 0 and job.done == job.total and not job.cancelled
    with pytest.raises(ZeroDivisionError):  # what the callable raises comes out as it is
        job.run(lambda: 1 / 0)


def test_a_job_cancelled_before_its_start_raises_at_the_first_batch():
    job = ks.Job()
    job.cancel()
    assert job.cancelled
    with pytest.raises(ks.Cancelled):
        job.run(lambda: ks.verdicts(ks.Config(FIRST), bands=True))
    assert job.done == 0
    assert issubclass(ks.Cancelled, Exception)


def test_a_running_job_is_cancelled_from_another_thread_long_before_its_end(capfd):
    cfg = ks.Config(FIRST)
    start = time.perf_counter()
    ks.verdicts(cfg, bands=True, samples=8)
    small = time.perf_counter() - start  # the whole 8-run batch; the long job is 400 times that uncancelled
    job, outcome = ks.Job(), []

    def work():
        try:
            outcome.append(job.run(lambda: ks.verdicts(cfg, bands=True, samples=3200)))
        except BaseException as e:  # noqa: BLE001 - the type is what the test is about
            outcome.append(e)

    worker = threading.Thread(target=work)
    worker.start()
    deadline = time.perf_counter() + 300  # 9 s here; a runner is several times slower
    while job.done == 0 and time.perf_counter() < deadline:
        time.sleep(0.01)
    assert job.done > 0
    cancelled_at = time.perf_counter()
    job.cancel()
    worker.join(timeout=300)
    ended_after = time.perf_counter() - cancelled_at
    assert not worker.is_alive() and isinstance(outcome[0], ks.Cancelled)
    assert ended_after < 5 * small + 2.0  # the runs under way finish, no new one starts
    assert 0 < job.done < job.total
    # Quietly: no panic message nor traceback on the error stream (PyO3 prints one where it fetches a PanicException).
    assert "PanicException" not in capfd.readouterr().err


def test_faults_are_listed_injected_and_reported():
    cfg = ks.Config(LAST)
    table = ks.faults(cfg)
    assert len(table["part"]) == len(table["kind"]) == len(table["ok"]) == len(table["reason"]) > 10
    # A refusal says what to do, a fault that is taken says nothing.
    refused = [r for ok, r in zip(table["ok"], table["reason"]) if not ok]
    assert all(r for r in refused) and all(not r for ok, r in zip(table["ok"], table["reason"]) if ok)
    # The first fault that is taken: injected through the config, it shows in the report of a stepped run and of `fault_run`.
    k = table["ok"].index(True)
    cfg["fault"] = [{"part": table["part"][k], "kind": table["kind"][k], "severity": 0.5, "start_s": 0.0005}]
    sim = ks.Sim(cfg)
    assert sim.fault_report()["begun"] == [False]
    for _ in range(3):
        sim.step()
    report = sim.fault_report()
    assert report["part"] == [table["part"][k]] and report["begun"] == [True]
    assert report["severity"][0] == pytest.approx(0.5) and report["detected_by"] == [None]
    assert ks.fault_run(cfg, time=0.05)["severity"][0] == pytest.approx(0.5)
    with pytest.raises(ValueError):
        ks.fault_run(cfg, time=-1.0)
    # The run is capped in base steps, whatever the machine's step: refused before it starts, not run for hours.
    with pytest.raises(ValueError, match="base steps"):
        ks.fault_run(cfg, time=1e9)


def test_a_fault_is_injected_into_a_running_sim_and_a_refused_one_says_why():
    cfg = ks.Config(LAST)
    table = ks.faults(cfg)
    k = table["ok"].index(True)
    sim = ks.Sim(cfg)
    for _ in range(3):
        sim.step()
    sim.inject_fault(table["part"][k], table["kind"][k], 0.25)
    sim.step()
    report = sim.fault_report()
    assert report["part"] == [table["part"][k]] and report["begun"] == [True]
    assert report["severity"][0] == pytest.approx(0.25) and report["start_s"][0] > 0
    refused = table["ok"].index(False)
    with pytest.raises(ValueError) as e:
        sim.inject_fault(table["part"][refused], table["kind"][refused])
    assert table["reason"][refused] in str(e.value) or str(e.value)
    assert len(sim.fault_report()["part"]) == 1
    with pytest.raises(ValueError):
        sim.inject_fault("a:b", "c")


def test_identify_with_step_from_on_a_trace_of_a_header_only_is_refused_not_a_panic(tmp_path):
    header_only = tmp_path / "header-only.csv"
    signals = ks.signals(ks.Config(FIRST))
    header_only.write_text(",".join(f"{i}[{u}]" for i, u in zip(signals["id"], signals["unit"])) + "\n")
    try:
        ks.identify(trace_file=header_only, config=ks.Config(FIRST), step_from=0.1)
    except ValueError:
        pass  # a refusal is right; a PanicException (a BaseException) is not


def test_a_drawing_runs_in_its_frame():
    drawing = (ROOT / "examples" / "plate.dxf").read_text()
    cfg = ks.Config(FIRST)
    cfg.set("program.frame_origin_m = [0.4, 0.0, 0.2]")
    assert ks.path_notes(cfg, drawing, path_file="plate.dxf") == ["Contours in the drawing: 2"]
    assert ks.analyze(cfg, path=drawing, path_file="plate.dxf")["cycle_s"][0] > 0


def test_run_takes_a_g_code_path_as_verdicts_do():
    program = (ROOT / "examples" / "pocket.nc").read_text()
    cfg = ks.Config(FIRST)
    ks.verdicts(cfg, path=program, path_file="pocket.nc")
    data = ks.run(cfg, path=program, path_file="pocket.nc", time=0.1)
    assert len(data["time"]) > 1
    assert len(ks.analyze(cfg, path=program, path_file="pocket.nc")["motor"]) > 0


def test_a_value_that_never_ends_is_refused_not_a_crash():
    import itertools

    cfg = ks.Config(FIRST)
    loop = []
    loop.append(loop)
    for endless in (loop, itertools.count()):
        with pytest.raises(ValueError):
            cfg["sim.dt_s"] = endless


def test_a_verdicts_formula_gives_its_number():
    rows = {(r["check"], r["motor"]): r for r in ks.explain(ks.Config(ks.machines()[1]["id"]))}
    s1 = next(r for (check, _), r in rows.items() if check == "motor-s1")
    a, t = (term["value"] for term in s1["formula"]["terms"])
    assert s1["formula"]["text"] == "sqrt(A / T)" and math.isclose(math.sqrt(a / t), s1["value"], rel_tol=1e-12)
    assert s1["lines"][0].startswith("Value: sqrt(A / T) = sqrt(")


def test_why_order_place_and_design_match_the_cli(tmp_path):
    axis = ks.machines()[1]["id"]  # the single belt axis
    cfg = ks.Config(axis)
    answer = ks.why(cfg)
    rows = cli("why", axis)
    shares = [r for r in rows if r["kind"] == "share"]
    np.testing.assert_allclose([s["seconds"] for s in answer["shares"]], floats(shares, "seconds"), atol=1e-4)
    levers = [r for r in rows if r["kind"] == "lever"]
    assert [lv["path"] for lv in answer["levers"]] == [r["what"] for r in levers]
    np.testing.assert_allclose([lv["cycle_s"] for lv in answer["levers"]], floats(levers, "cycle_s"), atol=1e-4)
    # The config of a lever is the change made: it runs as the lever says.
    lever = answer["levers"][0]
    assert ks.analyze(lever["config"])["cycle_s"][0] == pytest.approx(lever["cycle_s"])
    assert answer["sentences"] and ks.why(cfg, lang="de")["sentences"] != answer["sentences"]

    with pytest.raises(ValueError):
        ks.best_order(cfg)  # one job has no order
    with pytest.raises(ValueError):
        ks.best_place(cfg, goal="beauty")
    found = ks.best_place(cfg, goal="energy")
    rows = cli("place", axis, "--goal", "energy")
    np.testing.assert_allclose(found["places"]["shift_x_m"], floats(rows, "shift_x_m"), atol=1e-4)
    assert [r["best"] for r in rows].index("true") == found["best"]

    task = 'pick = [-0.15, 0.0, 0.0]\nplace = [0.15, 0.0, 0.0]\ndwell_s = 0.05\npayload_kg = 5.0\nrate_per_min = 40\nmount = "free"\n'
    file = tmp_path / "task.toml"
    file.write_text(task, encoding="utf-8")
    found = ks.design(task, machines=[axis], series="1FK2104", quick=True)
    rows = cli("design", str(file), "--machines", axis, "--series", "1FK2104", "--quick")
    for role in ("lightest", "fastest", "economical"):
        row = next(r for r in rows if role in r["role"].split(";"))
        mine = found["proposals"][role]
        assert (mine["motor"], mine["meets"]) == (row["motor"], True)
        assert mine["cycle_s"] == pytest.approx(float(row["cycle_s"]), abs=1e-4)
        assert ks.analyze(mine["config"])["cycle_s"][0] == pytest.approx(mine["cycle_s"])
    with pytest.raises(ValueError):
        ks.design("pick = 3", machines=[axis])


def test_a_stand_and_its_profiles_are_the_command_lines():
    """The table under the belt axis and the profiles for it, as `sim-cli stand` works them out."""
    axis = next(m["id"] for m in ks.machines() if m["id"].startswith("single"))
    cfg = ks.Config(axis)
    with pytest.raises(ValueError):
        ks.stand(cfg)  # no stand yet
    mine = ks.stand(cfg, table=[1.4, 0.6, 0.8], profile="8 40x40")
    rows = cli("stand", axis, "--table", "1.4x0.6x0.8", "--profile", "8 40x40")
    np.testing.assert_allclose(mine["members"]["weight_kg"], floats(rows, "weight_kg"), atol=1e-3)
    assert mine["weight_kg"] > 0 and mine["first_modes_hz"][0] > 0
    found = ks.profile_choices(mine["config"])
    assert list(found["weight_kg"]) == sorted(found["weight_kg"]) and all(found["ok"])


def test_what_the_tool_can_do_is_the_command_lines():
    """The belt axis's tool at the start: speed, acceleration, force and stiffness, as `sim-cli capability` tells them."""
    axis = next(m["id"] for m in ks.machines() if m["id"].startswith("single"))
    mine, rows = ks.capability(ks.Config(axis)), cli("capability", axis)
    assert mine["quantity"] == [r["quantity"] for r in rows] and mine["sentences"]
    for column in ("x", "y", "z", "least", "most"):
        np.testing.assert_allclose(mine[column], floats(rows, column), atol=1e-6)
    assert mine["x"][0] > 0 and mine["y"][0] == 0
    with pytest.raises(ValueError):
        ks.capability(ks.Config(axis), pose=[0.1, 0.2])
    with pytest.raises(ValueError):
        ks.urdf_as_machine_file("<robot", "arm")


def test_a_line_matches_the_cli_and_opens_no_file_without_a_folder():
    file = ROOT / "examples" / "line.toml"
    text = file.read_text(encoding="utf-8")
    mine = ks.line(text, folder=str(file.parent), repeats=2, time_s=300.0, full_s=0.5)
    rows = cli("line", str(file), "--repeats", "2", "--time", "300")
    machines = [r for r in rows if r["kind"] == "machine"]
    np.testing.assert_allclose(mine["quick"]["machines"]["picks_per_min"], floats(machines, "picks_per_min"), atol=0.01)
    assert mine["full"]["machines"]["name"] == ["first", "second"] and mine["clearance_m"] > 0
    assert len(mine["sentences"]) >= 6
    with pytest.raises(ValueError, match="without config and set"):
        ks.line(text, folder=None)


def test_own_parts_stand_over_the_catalogue(tmp_path):
    # In a process of its own: a catalogue holds for the whole process.
    folder = tmp_path / "acme"
    folder.mkdir()
    (folder / "motors_xm.csv").write_text(
        "part_number,line_voltage_v,static_torque_nm,stall_current_a,rated_speed_rad_s,max_torque_nm,max_current_a,"
        "max_speed_rad_s,rotor_inertia_kgm2,mass_kg\nXM-1,400,2,2,300,6,6.5,500,0.00004,2.4\n"
    )
    code = (
        "import sys, kinematics_sim as ks\n"
        "ks.use_catalog(extra=sys.argv[1])\n"
        "print(set(ks.sizing(ks.Config(ks.machines()[1]['id']), supply='acme-400v')['motor']))\n"
        "try: ks.use_catalog(extra=sys.argv[1])\n"
        "except ValueError as e: print(e)\n"
    )
    out = subprocess.run([sys.executable, "-c", code, str(tmp_path)], capture_output=True, text=True)
    assert out.returncode == 0, out.stderr
    assert out.stdout.startswith("{'XM-1'}") and "already chosen" in out.stdout


def test_a_project_holds_variants_to_requirements(tmp_path):
    c = ks.Config(ks.machines()[1]["id"])
    c["mass.payload_kg"] = 3.0
    text = (
        '[project]\nname = "Cell"\n'
        '[[requirement]]\nname = "Payload"\nof = "mass.payload_kg"\nmin = 2.5\n'
        '[[requirement]]\nname = "Price"\nof = "price"\nmax = 10\n'
        '[[variant]]\nname = "Mine"\nmachine = "mine"\n'
    )
    path = tmp_path / "offer.pdf"
    out = ks.project_check(text, configs={"mine": c}, folder=None, offer="Mine", path=str(path))
    row = out["variants"][0]
    assert row["requirements"]["Payload"] == {"value": 3.0, "ok": True}
    assert row["requirements"]["Price"] == {"value": None, "ok": None} and row["meets"] is not True
    assert path.read_bytes().startswith(b"%PDF")
    with pytest.raises(ValueError, match="requirement"):
        ks.project_check(text.replace("min = 2.5", ""), configs={"mine": c}, folder=None)


def test_the_linear_model_is_the_machines_mechanics(tmp_path):
    cfg = ks.Config(ks.machines()[1]["id"])
    m = ks.linearise(cfg, path=str(tmp_path / "model.py"))
    n, inputs, outputs = len(m["states"]), len(m["inputs"]), len(m["outputs"])
    assert m["A"].shape == (n, n) and m["B"].shape == (n, inputs) and m["C"].shape == (outputs, n)
    # The file, run, gives the same matrices.
    space: dict = {}
    exec((tmp_path / "model.py").read_text(encoding="utf-8"), space)  # noqa: S102
    assert np.allclose(space["A"], m["A"]) and space["states"] == m["states"] and space["drives"] == m["drives"]
    # Without friction the axis is free: one push, and it goes on: an eigenvalue at 0 twice.
    assert sum(abs(np.linalg.eigvals(m["A"])) < 1.0) >= 1
    with pytest.raises(ValueError):
        ks.linearise(cfg, friction="some")


def test_the_error_budget_adds_up_and_the_cycle_is_learnt():
    cfg = ks.Config(ks.machines()[1]["id"])
    for m in ks.error_budget(cfg):
        bars = m["bars"]
        signed = sum(v for v, r in zip(bars["value"], bars["random"]) if not r)
        assert m["total"] > 0 and math.isclose(signed + m["rest"], m["total"], rel_tol=1e-9)
    r = ks.learn(cfg, source="tool", passes=5)
    rms = r["passes"]["tool_rms"]
    assert len(rms) == 6 and rms[-1] < 0.1 * rms[0] and max(r["factor"]["factor"]) <= 0.9
    assert len(r["table"]["time"]) == len(r["table"]["x"]) and r["sentences"]
    with pytest.raises(ks.ConfigError if hasattr(ks, "ConfigError") else ValueError):
        ks.learn(cfg, gain=2.5)


def test_the_tolerances_are_findings_and_a_bar(tmp_path):
    config = ks.Config(FIRST)
    config["tolerances.class"] = "f"
    found = ks.tolerances(config, poses=2, samples=200, report=str(tmp_path / "t.html"))
    rows = {(r["quantity"], r["of"]): r["value"] for r in found["rows"]}
    assert 0 < rows["tolerance_mean", "workspace"] < rows["tolerance_95", "workspace"] < rows["tolerance_997", "workspace"]
    assert found["notes"] and (tmp_path / "t.html").exists()
    # The same draw gives the same figures.
    again = ks.tolerances(config, poses=2, samples=200)
    assert [r["value"] for r in again["rows"]] == [r["value"] for r in found["rows"]]
    with pytest.raises(ValueError):
        ks.tolerances(config, samples=0)
    assert all(m["geometry"] > 0 for m in ks.error_budget(config))


def test_the_safety_distance_and_the_cabinet_are_findings(tmp_path):
    config = ks.Config(ks.machines()[1]["id"])  # few uncertain values, so the worst stop is found soon
    config["safety.device"] = "scanner"
    config["safety.detection_capability_m"] = 0.07
    found = ks.safety(config, stops=2, report=str(tmp_path / "s.html"))
    rows = {r["quantity"]: r for r in found["rows"]}
    # ISO 13855: 1.6 m/s times the whole stopping time, and C = 1200 mm - 0.4 H for a level field H over the floor.
    wanted = 1.6 * rows["total_stopping_time"]["value"] + 1.2 - 0.4 * 0.3
    assert math.isclose(rows["safety_distance"]["value"], wanted, rel_tol=1e-9)
    assert (tmp_path / "s.html").read_text(encoding="utf-8").count("<tr") > 5
    cabinet = {r["quantity"]: r for r in ks.electrics(config, lang="de")["rows"]}
    assert cabinet["fuse"]["ok"] and cabinet["motor_cable_section"]["unit"] == "mm²"
    supply = {(r["quantity"], r["of"]): r for r in ks.supply_networks(config)["rows"]}
    assert supply["link_lowest", "dip"]["value"] <= supply["link_lowest", "cycle"]["value"]
    # The worst stop within the bounds is no shorter than the one as configured, and a given setting is not called missing.
    stops = {(r["quantity"], r["of"]): r for r in ks.stopping(config, category=1, stops=2, bands=2)["rows"]}
    as_set = stops["stopping_time", ""]
    assert as_set["low"] <= as_set["value"] <= as_set["high"]
    assert stops["stopping_time", "worst-case"]["value"] >= as_set["value"]
    missing = next(n for n in found["notes"] if n.startswith("Not given"))
    assert "safety.device =" not in missing and "safety.edition =" in missing
    with pytest.raises(ValueError):
        ks.stopping(config, category=3)
    limits = {(r["quantity"], r["of"]): r for r in ks.contact_limits(config)["rows"]}
    assert 0 < limits["contact_least_speed", "hand"]["value"] < 2
    levels = {r["quantity"]: r for r in ks.performance_level(config)["rows"]}
    assert levels["performance_level"]["limit"] == levels["required_performance_level"]["value"]
    rows = ks.accuracy(config, points=2, repeats=2, bands=2)["findings"]["rows"]
    assert all(r["low"] <= r["value"] <= r["high"] for r in rows)


def test_a_measuring_run_brings_the_model_to_the_machine(tmp_path):
    # The first machine with one motor and a carriage to weigh.
    configs = (ks.Config(m["id"]) for m in ks.machines())
    config = next(c for c in configs if "mass.carriage_kg" in c.leaves() and len(c["start.pose"]) == 1)
    names = ks.measuring_runs(config, tmp_path, lang="de")
    assert "fit-tool.csv" in names and "anleitung.txt" in names
    real = config.copy()
    real["mass.carriage_kg"] = 5.0
    real["effects.payload"] = False  # driven empty, as the instructions say
    def record(name):
        way = (tmp_path / f"{name}-tool.csv").read_text(encoding="utf-8")
        seen = ks.run(real, trajectory=way, time=float(way.split()[-1].split(",")[0]))
        trace = tmp_path / f"{name}.csv"
        np.savetxt(trace, np.column_stack(list(seen.values())), delimiter=",", header=",".join(seen), comments="")
        return trace

    fit, check = record("fit"), record("check")
    with pytest.raises(ValueError):
        ks.measure(config, trace_file=check, checks=[check])
    found = ks.measure(config, trace_file=fit, checks=[check])
    assert found["passed"] and abs(found["config"]["mass.carriage_kg"] - 5.0) < 0.05


def test_a_step_file_becomes_a_machine(tmp_path):
    step = ROOT / "crates/sim-components/tests/step/block.step"
    (solid,) = ks.cad_solids(step)
    bore = next(f for f in solid["faces"] if f["moves"] == "turns")
    plan = f"""up = "z"
[[joint]]
name = "arm"
moves = "turns"
origin_m = {list(bore["origin_m"])}
axis = {list(bore["axis"])}
min_rad = -1.0
max_rad = 1.0
[[part]]
solid = 0
name = "{solid["name"]}"
link = 1
density_kgm3 = 7850.0
"""
    (mass,) = ks.from_cad(step, plan, tmp_path / "mine.toml")
    assert math.isclose(mass, 7850.0 * solid["volume_m3"], rel_tol=1e-9)
    assert (tmp_path / "mine-meshes" / "link-1.glb").exists()
    assert ks.run(ks.Config(machine_file=tmp_path / "mine.toml"), time=0.1)["time"][-1] > 0.09


def test_export_writes_what_the_ending_says(tmp_path):
    config, book, model = ks.Config(FIRST), tmp_path / "all.xlsx", tmp_path / "model.xml"
    ks.export(config, book, time=0.05)
    spaces = {"m": "http://schemas.openxmlformats.org/spreadsheetml/2006/main"}
    with zipfile.ZipFile(book) as z:
        sheets = ElementTree.fromstring(z.read("xl/workbook.xml")).findall(".//m:sheet", spaces)
        assert [s.get("name") for s in sheets] == ["analyze", "verdicts", "parts", "run"]
        rows = ElementTree.fromstring(z.read("xl/worksheets/sheet1.xml")).findall(".//m:row", spaces)
    texts = [[c.findtext(".//m:t", None, spaces) for c in row] for row in rows]
    peak = texts[0].index("peak_torque_nm")
    # A number as a number, the one `analyze` gives; a row per motor under the header.
    wanted = ks.analyze(config)["peak_torque_nm"]
    assert [float(row[peak].findtext("m:v", None, spaces)) for row in rows[1:]] == list(wanted)
    ks.export(config, model)
    assert ElementTree.parse(model).getroot().tag == "mujoco"
    with pytest.raises(ValueError, match="xlsx"):
        ks.export(config, tmp_path / "a.dwg")
    with pytest.raises(ValueError, match="time and every"):
        ks.export(config, model, time=1.0)


def test_a_result_says_what_it_was_made_with():
    config = ks.Config(FIRST)
    result = ks.analyze(config)
    made = result.made_with
    assert made["version"] == ks.__version__ == ks.build()["version"]
    assert re.fullmatch("[0-9a-f]{64}", made["config_sha256"]) and re.fullmatch("[0-9a-f]{64}", made["catalogue_sha256"])
    assert made["assumed"] and {"key", "value", "source"} <= made["assumed"][0].keys()
    # The same values give the same hash, another value another one.
    assert ks.Config(FIRST, text=config.to_toml()).made_with()["config_sha256"] == made["config_sha256"]
    config["mass.payload_kg"] = config["mass.payload_kg"] + 0.5
    assert config.made_with()["config_sha256"] != made["config_sha256"]


def test_an_older_config_is_read_with_a_warning():
    text = ks.Config(FIRST).to_toml().replace("format_version = 1", "format_version = 0")
    with pytest.warns(UserWarning, match="0 -> 1"):
        old = ks.Config(FIRST, text=text)
    assert old["format_version"] == 1
    with pytest.raises(ValueError, match="99"):
        ks.Config(FIRST, text=text.replace("format_version = 0", "format_version = 99"))


def test_all_loops_strength_and_full_physics_are_findings():
    config = ks.Config(ks.machines()[1]["id"])
    config["effects.gearbox_backlash"] = False
    rows = {r["quantity"]: r for r in ks.coupled_margins(config)["rows"]}
    alone = ks.margins(config)
    # One motor: all loops together are that loop, at the last pose of both.
    assert math.isclose(rows["mimo_sensitivity_peak"]["value"], alone["peak_sensitivity"][-1], rel_tol=0.02)
    with pytest.raises(ValueError, match="strength"):
        ks.strength(config)
    config["ratings.required_life_h"] = 1000.0
    signals = ks.signals(config)
    force = next(i for i, unit in zip(signals["id"], signals["unit"]) if unit == "N")
    config["strength.strut"] = [
        {"id": "rod", "force": force, "length_m": 1.0, "round_mm": [20.0, 0.0], "young_modulus_pa": 73.1e9,
         "yield_strength_pa": 324e6, "safety_factor": 1.0, "material": "aluminium"}
    ]
    judged = {r["quantity"]: r for r in ks.strength(config)["rows"]}
    # By hand: Euler's load is 5666.4 N, yielding 101788 N, so the slenderness is sqrt(17.963) = 4.2383; EN 1999-1-1 class B:
    # phi = (1 + 0.32 * 4.2383 + 17.963) / 2 = 10.160, it bears 101788 / (10.160 + sqrt(10.160^2 - 17.963)) = 5249 N. The
    # force is the run's own highest.
    peak = np.abs(ks.run(config, cycle=True)[force]).max()
    assert math.isclose(judged["strut-buckling"]["value"], peak / 5249, rel_tol=0.02)
    full = ks.full_physics(config)
    assert any(r["before"] is not None and r["before"] != r["value"] for r in full["rows"]) and full["notes"]
