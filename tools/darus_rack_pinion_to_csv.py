"""Turn a recording of the ISW rack-and-pinion test bench (DaRUS, CC BY 4.0: doi:10.18419/darus-6452) into the CSV of
datasets/isw-rack-pinion-axis/.

The source is a tab-separated table at 4 kHz: time, the table's position, speed and acceleration setpoint, the table's
position on the scale in its guide rail (x_S), the motor's angle as table travel (x_M) and the motor's torque setpoint.
This takes every fourth sample (1 ms), and the motor's speed, which the source does not have, from x_M over the 4 kHz
samples: the central difference over 1 ms, (x(t + 0.5 ms) - x(t - 0.5 ms)) / 1 ms.

    python -I tools/darus_rack_pinion_to_csv.py acc_1_0_comp_off.tab OUT.csv

Needs numpy (not a dependency of the project).
"""

import sys

import numpy as np

STEP = 4


def main(source, out):
    with open(source, encoding="utf-8") as f:
        names = [n.strip().strip('"') for n in f.readline().split("\t")]
    assert names == ["time", "x_Sset", "v_Sset", "a_Sset", "x_S", "x_M", "tau_Mset"], names
    t, x_set, _, _, x_s, x_m, torque = np.loadtxt(source, delimiter="\t", skiprows=1).T
    assert np.allclose(np.diff(t), 2.5e-4, atol=1e-9), "the source is not at 4 kHz"
    half = STEP // 2
    at = np.arange(STEP, len(t) - STEP, STEP)
    speed = (x_m[at + half] - x_m[at - half]) / (STEP * 2.5e-4)
    columns = [
        ("time [s]", t[at] - t[at[0]], "%.6f"),
        ("table setpoint [m]", x_set[at], "%.8f"),
        ("table position [m]", x_s[at], "%.8f"),
        ("motor position [m]", x_m[at], "%.8f"),
        ("motor speed [m/s]", speed, "%.6f"),
        ("torque setpoint [Nm]", torque[at], "%.5f"),
    ]
    with open(out, "w", newline="\n", encoding="utf-8") as w:
        w.write(",".join(c[0] for c in columns) + "\n")
        for row in zip(*(c[1] for c in columns)):
            w.write(",".join(fmt % v for v, (_, _, fmt) in zip(row, columns)) + "\n")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
