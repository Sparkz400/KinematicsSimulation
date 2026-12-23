"""Diagnosis, workspace, parts, gear ratio, machines compared, loops tuned, drive parameters and files upgraded: the same as
sim-cli has them."""

import math
import subprocess

import numpy as np
import pytest

import kinematics_sim as ks
from test_kinematics_sim import CLI, FIRST, cli

IDS = [m["id"] for m in ks.machines()]
AXIS = IDS[1]  # the single belt axis


def numbers(rows, column):
    return [float(r[column]) if r[column] else math.nan for r in rows]


def test_a_diagnosis_matches_the_cli(tmp_path):
    cfg = ks.Config(AXIS)
    with pytest.raises(ValueError):
        ks.diagnose(cfg)  # no fault to look for
    cfg["fault"] = [{"part": "gearbox", "kind": "tooth_skip", "severity": 1.0, "start_s": 0.0}]
    report = tmp_path / "found.html"
    found = ks.diagnose(cfg, report=str(report))
    if not CLI.exists():
        pytest.skip("build sim-cli first: cargo build -p sim-cli --release")
    said = subprocess.run([str(CLI), "diagnose", AXIS, "--fault", "gearbox:tooth_skip"], capture_output=True, check=True)
    assert found["sentences"] == said.stdout.decode("utf-8").splitlines()
    signals = found["signals"]
    # The strongest first: the share is the difference over the healthy range.
    assert signals["signal"][0] in found["sentences"][0] and (np.diff(signals["share"]) <= 0).all()
    assert found["place"]["kind"] in ("turning", "along", "everywhere", "unclear", "too-small", "nothing")
    assert found["sentences"] and ks.diagnose(cfg, lang="de")["sentences"] != found["sentences"]
    assert found.made_with["machine"] == AXIS
    text = report.read_text(encoding="utf-8")
    assert all(s in text for s in signals["signal"][:3])


def test_a_workspace_map_matches_the_cli(tmp_path):
    with pytest.raises(ValueError, match="three axes"):
        ks.workspace(ks.Config(AXIS))
    machine = next(i for i in IDS if i.startswith("delta") and len(ks.Config(i)["start.pose"]) == 3)
    cfg = ks.Config(machine)
    report = tmp_path / "map.pdf"
    found = ks.workspace(cfg, points=9, report=str(report))
    rows = cli("workspace", machine, "--points", "9")
    x, y = np.meshgrid(found["x"], found["y"])
    columns = list(rows[0])
    np.testing.assert_allclose(x.ravel(), numbers(rows, columns[0]), atol=1e-6)
    np.testing.assert_allclose(y.ravel(), numbers(rows, columns[1]), atol=1e-6)
    np.testing.assert_allclose(found["condition"].ravel(), numbers(rows, "condition"), rtol=1e-3)
    goes = np.array([r["goes"] == "1" for r in rows])
    assert (found["goes"].ravel() == goes).all() and 0 < goes.mean() < 1
    # The figures over the map, from the rows themselves: of the nodes within the travel range, those it reaches.
    acceleration = np.array(numbers(rows, "acceleration_m_s2"))
    worst = max(c for c, g in zip(numbers(rows, "condition"), goes) if g)
    assert found["worst_condition"] == pytest.approx(worst, rel=1e-3)
    assert found["least_acceleration_m_s2"] == pytest.approx(np.nanmin(acceleration[goes]), rel=1e-3)
    assert found["most_acceleration_m_s2"] == pytest.approx(np.nanmax(acceleration[goes]), rel=1e-3)
    assert 0 < found["reached_share"] <= 1 and 0 <= found["above_rated_share"] <= 1
    assert report.read_bytes().startswith(b"%PDF")
    for points in (1, 100_000):
        with pytest.raises(ValueError, match="points"):
            ks.workspace(cfg, points=points)
    with pytest.raises(ValueError, match="third axis"):
        ks.workspace(cfg, z=99.0)


def test_the_parts_match_the_cli_and_a_missing_price_leaves_no_total(tmp_path):
    motor, supply = "1FK2205-4AF", "400v"
    sets = [f'parts.motor = "{motor}"', f'parts.motor_supply = "{supply}"']
    cfg = ks.Config(FIRST)
    assert ks.parts(cfg)["part_number"] == []
    for line in sets:
        cfg.set(line)
    report = tmp_path / "parts.html"
    found = ks.parts(cfg, report=str(report))
    rows = cli("parts", FIRST, *[a for s in sets for a in ("--set", s)])
    assert found["part_number"] == [r["part_number"] for r in rows] and motor in found["part_number"]
    assert found["maker"] == [r["maker"] for r in rows]
    np.testing.assert_allclose(found["mass_kg"], numbers(rows, "mass_kg"), atol=0.006)
    assert [";".join(e) for e in found["estimated"]] == [r["estimated"] for r in rows]
    assert motor in report.read_text(encoding="utf-8") and "price" not in found
    weighed = [m for m in found["mass_kg"] if not math.isnan(m)]
    assert found["total"]["mass_kg"] == pytest.approx(sum(weighed))
    # Every piece at 100: the total is 100 times the count; one article without a price, and there is none.
    lines = [f"{name},100" for name in found["part_number"]]
    priced = ks.parts(cfg, prices="\n".join(["part_number,price", *lines]))
    assert priced["total"]["price"] == pytest.approx(100 * sum(found["count"])) and priced["total"]["price_missing"] == []
    short = ks.parts(cfg, prices="\n".join(["part_number,price", "other,1"]))
    assert short["total"]["price"] is None and motor in short["total"]["price_missing"]
    with pytest.raises(ValueError, match="line"):
        ks.parts(cfg, prices=f"part_number,price\n{motor},much")


def test_the_gear_ratio_matches_the_cli():
    found = ks.transmission(ks.Config(AXIS), count=3)
    rows = cli("transmission", AXIS, "--count", "3")
    assert found["kind"] == [r["kind"] for r in rows]
    for column in ("value", "torque_per_acceleration", "inertia_ratio", "cycle_s"):
        np.testing.assert_allclose(found[column], numbers(rows, column), rtol=1e-3, atol=1e-4)
    assert found["best"] in found["value"] and found["torque_unit"] == rows[0]["torque_unit"]
    for wrong in ({"key": "mass.payload_kg"}, {"count": 1}, {"low": 5.0, "high": 1.0}):
        with pytest.raises(ValueError):
            ks.transmission(ks.Config(AXIS), **wrong)


@pytest.mark.slow
def test_machines_compared_match_the_cli(tmp_path):
    task = "pick = [-0.15, 0.0, 0.0]\nplace = [0.15, 0.0, 0.0]\nlift_m = 0.025\ndwell_s = 0.05\npayload_kg = 1.0\nrate_per_min = 30\n"
    file = tmp_path / "task.toml"
    file.write_text(task, encoding="utf-8")
    found = ks.compare_kinematics(task, [AXIS, ks.Config(FIRST)], series="1FK2104")
    rows = cli("compare-kinematics", str(file), "--machines", f"{AXIS},{FIRST}", "--series", "1FK2104")
    assert found["machine"] == [r["machine"] for r in rows] == [AXIS, FIRST]
    assert found["motor"] == [r["motor"] for r in rows]
    np.testing.assert_allclose(found["cycle_s"], numbers(rows, "cycle_s"), rtol=1e-3, atol=1e-4)


def test_machines_compared_refuse_what_makes_no_sense():
    for task, machines, more in (
        ("pick = 3", [AXIS], {}), ("", [], {}), ("", ["no-such-machine"], {}), ("", [AXIS], {"rank_by": "beauty"}),
    ):
        with pytest.raises((ValueError, KeyError)):
            ks.compare_kinematics(task, machines, **more)


@pytest.mark.slow
def test_the_tuned_loops_match_the_cli():
    cfg = ks.Config(AXIS)
    found = ks.tune(cfg)
    rows = cli("tune", AXIS)
    gains = [r for r in rows if r["key"].endswith("velocity_kp_nm_s_rad")]
    np.testing.assert_allclose(found["kp_after"], numbers(gains, "after"), rtol=1e-6)
    np.testing.assert_allclose(found["phase_after_deg"], numbers(gains, "phase_after_deg"), atol=0.01)
    # The config given back holds the gains; the one passed in stays as it was.
    assert found["config"]["drive.velocity_kp_nm_s_rad"] == found["kp_after"][0] != cfg["drive.velocity_kp_nm_s_rad"]
    assert any(s.startswith("drive.velocity_kp_nm_s_rad=") for s in found["settings"])
    with pytest.raises(ValueError):
        ks.tune(cfg, phase_margin_deg=math.nan)


def test_the_drive_parameters_match_the_cli():
    cfg = ks.Config(AXIS)
    with pytest.raises(ValueError, match="s120"):
        ks.parameters(cfg, family="s7")
    found = ks.parameters(cfg, family="s210")
    rows = cli("parameters", AXIS, "--family", "s210")
    for column in ("motor", "key", "unit", "parameter", "name", "parameter_unit", "basis"):
        assert found[column] == [r[column] for r in rows]
    np.testing.assert_allclose(found["value"], numbers(rows, "value"))


def test_an_older_file_is_brought_up_to_date_as_text():
    text = ks.Config(AXIS).to_toml()
    assert ks.upgrade_text(text) == (text, [])
    old = "# mine\n" + text.replace("format_version = 1", "format_version = 0", 1)
    new, changes = ks.upgrade_text(old)
    assert changes and new.startswith("# mine\n") and ks.upgrade_text(new) == (new, [])
    with pytest.raises(ValueError):
        ks.upgrade_text("broken = [")
