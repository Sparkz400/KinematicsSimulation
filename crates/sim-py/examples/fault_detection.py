"""Teach a computer to tell faults apart: labelled recordings from the simulation, a nearest-neighbour classifier on a few figures
per signal, and its score on machines it has not seen.

    python crates/sim-py/examples/fault_detection.py [MACHINE] [FOLDER]

NumPy only. A real detector would take the recordings as they are; what matters here is the split: the runs of one draw are the
same machine, so a draw is either learned from or tested on, never both.
"""

import csv
import sys
import tempfile
from pathlib import Path

import numpy as np

import kinematics_sim as ks

KINDS = ["encoder_noise", "magnet_loss", "loop_gain_low", "commutation_offset", "winding_resistance_up", "current_offset"]


def figures(file: Path) -> np.ndarray:
    """Per signal its mean, its spread, and the spread of its change from sample to sample. Not the time, nor the label."""
    signals = np.loadtxt(file, delimiter=",", skiprows=1)[:, 1:-1]
    return np.concatenate([signals.mean(0), signals.std(0), np.diff(signals, axis=0).std(0)])


def main(machine: str, folder: Path, draws: int = 10) -> dict[str, float]:
    cfg = ks.Config(machine)
    cfg["effects.sensor_noise"] = True
    table = ks.faults(cfg)
    taken = [(p, k) for p, k, ok in zip(table["part"], table["kind"], table["ok"]) if ok and k in KINDS]
    cfg["fault"] = [{"part": p, "kind": k} for p, k in taken]
    print(ks.fault_dataset(cfg, folder, draws=draws, seed=1))

    with open(folder / "runs.csv", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    x = np.array([figures(folder / r["file"]) for r in rows if r["file"]])
    label = np.array([f"{r['part']} {r['kind']}".strip() for r in rows if r["file"]])
    draw = np.array([int(r["draw"]) for r in rows if r["file"]])

    test = draw >= draws * 2 // 3
    centre, spread = x[~test].mean(0), x[~test].std(0)
    x = (x - centre) / np.where(spread > 0, spread, 1.0)
    nearest = np.linalg.norm(x[test][:, None] - x[~test][None], axis=2).argmin(1)
    right = label[~test][nearest] == label[test]
    for name in sorted(set(label)):
        print(f"{name:40} {right[label[test] == name].mean():.0%}")
    print(f"right on {test.sum()} recordings of machines not learned from: {right.mean():.0%} (a guess: {1 / len(set(label)):.0%})")
    return {"runs": len(rows), "right": float(right.mean()), "classes": len(set(label))}


if __name__ == "__main__":
    name = sys.argv[1] if len(sys.argv) > 1 else ks.machines()[0]["id"]
    if len(sys.argv) > 2:
        main(name, Path(sys.argv[2]))
    else:
        with tempfile.TemporaryDirectory() as made:
            main(name, Path(made) / "faults")
