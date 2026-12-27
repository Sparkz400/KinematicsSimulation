"""The Python examples of examples/README.md run and print their tables (the sim-cli commands there are run by
crates/sim-cli/tests/examples.rs)."""

import os
import pathlib
import re
import subprocess
import sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[3]


def test_the_set_sweep_example_prints_one_row_per_value():
    out = subprocess.run([sys.executable, str(ROOT / "examples" / "payload_sweep.py")], cwd=ROOT,
                         capture_output=True, text=True, check=True).stdout.splitlines()
    assert out[0] == "payload_kg,peak_torque_nm,rms_torque_nm,thermal_utilisation,all_checks_pass"
    assert len(out) == 4, out
    # A heavier payload needs more peak torque.
    peaks = [float(row.split(",")[1]) for row in out[1:]]
    assert peaks == sorted(peaks), peaks


def test_the_fmu_controller_example_follows_its_move(tmp_path):
    # The FMU example of examples/README.md: a PD in torque mode through fmpy. Needs sim-cli and sim_fmi built.
    pytest.importorskip("fmpy")
    cli = pathlib.Path(os.environ.get("CARGO_TARGET_DIR", ROOT / "target")) / "release" / ("sim-cli.exe" if os.name == "nt" else "sim-cli")
    if not cli.exists():
        pytest.skip("build sim-cli and sim-fmi first: cargo build -p sim-cli -p sim-fmi --release")
    # The machine the example's own docstring exports (no machine name outside its crate: the architecture test).
    example = (ROOT / "examples" / "fmu_controller.py").read_text(encoding="utf-8")
    machine = re.search(r"sim-cli fmu (\S+) --out", example).group(1)
    fmu = tmp_path / f"{machine}.fmu"

    def example_run(*off):
        sets = [a for e in off for a in ("--set", f"effects.{e}=false")]
        subprocess.run([str(cli), "fmu", machine, "--out", str(fmu), *sets], cwd=ROOT, check=True)
        return subprocess.run([sys.executable, str(ROOT / "examples" / "fmu_controller.py"), str(fmu)], cwd=ROOT,
                              capture_output=True, text=True, check=True).stdout.splitlines()

    # The inertia at the motor as docs/python.md works it out by hand: (6 kg + 0.208 kg of belt) (0.0198944/5)^2
    # + 2e-5/25 + 0.43e-4 + 0.423e-4 = 1.844e-4 kg m^2, measured from two torques within 0.5 % of it on the rigid machine without
    # losses. As shipped the two runs differ in speed, so what grows with it does not cancel, and the belt rings.
    out = example_run("guide_friction", "motor_friction", "belt_stretch", "gearbox_efficiency", "torque_ripple",
                      "tooth_meshing", "gearbox_drag", "motor_stiction", "gearbox_lost_motion")
    measured = float(re.search(r"inertia at the motor (\S+) ", out[0]).group(1))
    assert abs(measured / 1.844e-4 - 1) < 5e-3, out[0]
    out = example_run()
    # The 20 rad move is followed within 0.2 rad (the README shows 0.097 at the peak).
    assert float(out[-1].split()[-2]) < 0.2, out[-1]
