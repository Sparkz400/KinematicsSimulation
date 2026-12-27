"""Turn recordings of ISW's gearbox test bench (University of Stuttgart, DaRUS, CC BY 4.0) into the CSV of
datasets/isw-cycloidal-warm-up/ and datasets/isw-cycloidal-transmission-error/.

--warm-up (doi:10.18419/darus-5015): per 10 s the means of the lubricant's, the housing's and the ambient temperature, of
the speed's amount and of the power (speed times torque, in which the inertia's share cancels over a stroke). The gearbox
swings to and fro in strokes of some 11 s, so the friction torque is that of the samples at a steady speed: those within
2 % of the window's 90th percentile, if they are a fifth of it or more; both 0 where it stands. The speed is taken times
the gearbox's ratio 185 (the dataset's README says why).

--error (doi:10.18419/darus-4454): the transmission error over the output's angle, the mean in
each of the bins of 0.1 degree the recording covers; bins it has no row in are left out.

    python -I tools/darus_gearbox_to_csv.py --warm-up SOURCE.tab OUT.csv
    python -I tools/darus_gearbox_to_csv.py --error SOURCE.tab OUT.csv

Needs numpy (not a dependency of the project).
"""

import sys

import numpy as np

RATIO = 185.0
MEAN_S = 10.0
STANDS = 0.05  # rad/s, the source's; its slowest run turns at 0.31
BIN_RAD = np.radians(0.1)


def read(source):
    with open(source, encoding="utf-8") as f:
        names = [n.strip().strip('"') for n in f.readline().split("\t")]
    return names, np.loadtxt(source, delimiter="\t", skiprows=1).T


def write(out, columns):
    with open(out, "w", newline="\n", encoding="utf-8") as w:
        w.write(",".join(c[0] for c in columns) + "\n")
        for row in zip(*(c[1] for c in columns)):
            w.write(",".join(fmt % v for v, (_, _, fmt) in zip(row, columns)) + "\n")


def bin_means(index, values):
    count = np.bincount(index)
    filled = count > 0
    return np.flatnonzero(filled), [np.bincount(index, v)[filled] / count[filled] for v in values]


def warm_up(source, out):
    names, (t, lubricant, housing, ambient, speed, torque) = read(source)
    assert names == ["t", "T_L", "T_H", "T_E", "theta_dot", "tau_f"], names
    index = ((t - t[0]) / MEAN_S).astype(int)
    whole = index < index[-1]  # the last window may be short
    at, means = bin_means(index[whole], [v[whole] for v in (lubricant, housing, ambient, abs(speed), speed * torque)])
    steady = []
    for k in at:
        w, tau = abs(speed[index == k]), abs(torque[index == k])
        level = np.percentile(w, 90)
        same = abs(w - level) <= 0.02 * level
        turns = level > STANDS and same.mean() >= 0.2
        steady.append((w[same].mean(), tau[same].mean()) if turns else (0.0, 0.0))
    steady_speed, steady_torque = np.array(steady).T
    columns = [
        ("time", at * MEAN_S, "%.1f"),
        ("lubricant temperature", means[0], "%.3f"),
        ("housing temperature", means[1], "%.3f"),
        ("ambient temperature", means[2], "%.3f"),
        ("mean speed", means[3] * RATIO, "%.3f"),
        ("power", means[4] * RATIO, "%.2f"),
        ("steady speed", steady_speed * RATIO, "%.3f"),
        ("steady torque", steady_torque, "%.4f"),
    ]
    write(out, columns)


def error(source, out):
    names, data = read(source)
    assert names == ["theta", "theta_TE"], names
    angle, error = data
    index = np.floor(angle / BIN_RAD).astype(int)
    _, means = bin_means(index - index.min(), [angle, error])
    write(out, [("output angle", means[0], "%.6f"), ("transmission error", means[1], "%.4e")])


if __name__ == "__main__":
    {"--warm-up": warm_up, "--error": error}[sys.argv[1]](sys.argv[2], sys.argv[3])
