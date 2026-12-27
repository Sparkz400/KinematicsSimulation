"""Reads the no-load running torque graphs of Harmonic Drive's component sets off the PDF's vector paths and writes
tools/harmonicdrive_no_load_readings.csv; with `--apply` it also fills the columns no_load_torque_nm and
no_load_torque_speed_rad_s of catalog/harmonicdrive/gearbox_{csf,csg,shg}.csv.

    python -I tools/extract_harmonicdrive_no_load.py Harmonic_Drive_Gears_EN_1053522.pdf [--apply]

Run it from catalog/ with the PDF (harmonicdrive.de, "Harmonic Drive Gears", 1053522, created 2025-09-22; URL in the
tables' meta files) kept in a folder of its own.

The graphs (Illustration 1.1.6 on printed page 41 for CSG-2A/HFUC-2A, 1.4.4 on page 86 for SHG-2A/HFUS-2A; HFUC is the
European name of the CSF) are vector art: a frame per input speed, grid lines, one curve per size of torque in N cm on a
logarithmic axis against temperature, all for ratio 100. Tables 1.1.14 and 1.4.17 give what to add at another ratio.
The curves are told apart by their order (they do not cross); the grid lines, the printed tick labels and the size
labels beside the curves' ends must agree with the axes, else the script stops.
"""
import csv
import math
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cataloglib import pdfvec  # noqa: E402

READINGS = Path(__file__).resolve().parent / "harmonicdrive_no_load_readings.csv"
HEADER = ["illustration", "size", "input_speed_rpm", "temperature_c", "no_load_torque_ncm"]
TEMPERATURES = (-10, 0, 10, 20, 30, 40)
SPEEDS = (500, 1000, 2000, 3500)
SPEED, TEMPERATURE = 2000, 20  # what the catalogue's column holds at

# illustration: PDF page (0-based), the x range its frames lie in, the sizes, the series read from it, N cm to add per ratio
GRAPHS = {
    "1.1.6": {
        "page": 20, "x": (700, 1100), "sizes": (8, 11, 14, 17, 20, 25, 32, 40, 45, 50, 58, 65, 80, 90),
        "series": ("CSF", "CSG"),
        "add": {30: (0.4, 0.7, 1.1, 1.8, 2.7, 5.0, 10.0, None, None, None, None, None, None, None),
                50: (0.2, 0.3, 0.5, 0.8, 1.2, 2.2, 4.5, 8.0, 11.0, 15.0, 22.0, 31.0, 55.0, 77.0),
                80: (None, None, 0.1, 0.1, 0.2, 0.3, 0.7, 1.2, 1.7, 2.3, 3.4, 4.7, 8.5, 12.0),
                100: (0.0,) * 14,
                120: (None, None, None, -0.1, -0.1, -0.2, -0.5, -0.9, -1.3, -1.7, -2.5, -3.5, -6.2, -8.7),
                160: (None, None, None, None, -0.3, -0.6, -1.2, -2.2, -3.0, -4.0, -6.1, -8.4, -15.0, -21.0)},
    },
    "1.4.4": {
        "page": 43, "x": (100, 500), "sizes": (14, 17, 20, 25, 32, 40, 45, 50, 58, 65), "series": ("SHG",),
        "add": {30: (1.2, 2.1, 3.1, 5.7, 11.7, None, None, None, None, None),
                50: (0.5, 0.9, 1.4, 2.5, 5.2, 9.2, 12.7, 17.0, 25.8, None),
                80: (0.1, 0.1, 0.2, 0.4, 0.8, 1.4, 2.0, 2.6, 4.0, 5.4),
                100: (0.0,) * 10,
                120: (None, -0.1, -0.2, -0.3, -0.6, -1.0, -1.4, -1.9, -2.9, -4.0),
                160: (None, None, -0.4, -0.7, -1.4, -2.5, -3.5, -4.6, -7.0, -9.7)},
    },
}


def at(curve, x):
    for (xa, ya), (xb, yb) in zip(curve, curve[1:]):
        if xa - 0.05 <= x <= xb + 0.05 and xb > xa:
            return ya + (yb - ya) * (x - xa) / (xb - xa)
    raise ValueError(f"no curve at x = {x}")


def read_frame(frame, strokes, texts, sizes, name):
    """{size: {temperature: N cm}} of one graph."""
    x0, x1, y0, y1 = frame
    torque = lambda y: 10 ** (-1 + 5 * (y - y0) / (y1 - y0))  # noqa: E731
    inside = [s for s in strokes if all(x0 - 0.2 <= x <= x1 + 0.2 and y0 - 0.2 <= y <= y1 + 0.2 for x, y in s)]
    grid = sorted({round((s[0][0] - x0) / (x1 - x0) * 5, 1) for s in inside if len(s) == 2 and abs(s[0][0] - s[1][0]) < 0.01
                   and abs(abs(s[0][1] - s[1][1]) - (y1 - y0)) < 0.5})
    if grid != [0, 1, 2, 3, 4, 5]:
        raise ValueError(f"{name}: temperature grid lines at {grid}")
    ticks = {float(t[0]): t[2] for t in texts if re.fullmatch(r"10*|0\.1", t[0]) and x0 - 25 < t[1] < x0 and y0 - 6 < t[2] < y1 + 2}
    off = [y - (y0 + (math.log10(v) + 1) / 5 * (y1 - y0)) for v, y in ticks.items()]
    if len(ticks) != 6 or max(off) - min(off) > 2:
        raise ValueError(f"{name}: tick labels {ticks} do not follow the axis")
    curves = sorted((sorted(s) for s in inside if len(s) > 20), key=lambda c: c[-1][1])
    if len(curves) != len(sizes):
        raise ValueError(f"{name}: {len(curves)} curves for {len(sizes)} sizes")
    xs = [x0 + (t + 10) / 50 * (x1 - x0) for t in TEMPERATURES]
    rows = [[at(c, x) for x in xs] for c in curves]
    if any(a >= b for lower, upper in zip(rows, rows[1:]) for a, b in zip(lower, upper)):
        raise ValueError(f"{name}: the curves cross")
    labels = sorted(((t[2], int(t[0])) for t in texts if re.fullmatch(r"\d\d?", t[0]) and x1 < t[1] < x1 + 8 and y0 + 5 < t[2] < y1))
    if [n for _, n in labels] != list(sizes) or any(abs(y - r[-1]) > 5 for (y, _), r in zip(labels, rows)):
        raise ValueError(f"{name}: size labels {labels} are not at the curves' ends")
    return {n: {t: torque(y) for t, y in zip(TEMPERATURES, r)} for n, r in zip(sizes, rows)}


def readings(pdf):
    data, objs = pdfvec.load(pdf)
    pages, rows = pdfvec.pages(data, objs), []
    for name, g in GRAPHS.items():
        paths, texts = pdfvec.interpret(pdfvec.content(objs, pages[g["page"]]))
        strokes = [s for p in paths if p["kind"] == "S" for s in p["subs"]]
        frames = []
        for s in strokes:
            xs, ys = [q[0] for q in s], [q[1] for q in s]
            if len(s) == 5 and 110 < max(xs) - min(xs) < 130 and max(ys) - min(ys) > 150 and g["x"][0] < min(xs) < g["x"][1]:
                frames.append((min(xs), max(xs), min(ys), max(ys)))
        if len(frames) != 4:
            raise ValueError(f"{name}: {len(frames)} graphs")
        for f in frames:
            title = [t for t in texts if t[0].startswith("Input speed") and abs(t[1] - f[0]) < 3 and 0 < t[2] - f[3] < 20]
            speed = int(re.search(r"\d+", title[0][0])[0])
            for size, curve in read_frame(f, strokes, texts, g["sizes"], f"{name}, {speed} r/min").items():
                rows += [{"illustration": name, "size": size, "input_speed_rpm": speed, "temperature_c": t,
                          "no_load_torque_ncm": f"{v:.4g}"} for t, v in curve.items()]
    return sorted(rows, key=lambda r: (r["illustration"], r["size"], r["input_speed_rpm"], r["temperature_c"]))


def no_load_for(series, size, ratio):
    """(N m, rad/s) at the input, 2000 r/min and 20 degC, as text, or ("", "") where the document has no value."""
    if not READINGS.exists():
        return "", ""
    for name, g in GRAPHS.items():
        n = int(size[len(series):])
        add = g["add"].get(int(ratio)) if series in g["series"] and n in g["sizes"] else None
        extra = add[g["sizes"].index(n)] if add else None
        if extra is not None:
            for r in csv.DictReader(open(READINGS, encoding="utf-8")):
                if (r["illustration"], int(r["size"]), int(r["input_speed_rpm"]), int(r["temperature_c"])) == (name, n, SPEED, TEMPERATURE):
                    return f"{(float(r['no_load_torque_ncm']) + extra) / 100:.3g}", repr(SPEED * math.pi / 30)
    return "", ""


def apply(folder):
    for series in ("CSF", "CSG", "SHG"):
        path = folder / f"gearbox_{series.lower()}.csv"
        rows = list(csv.DictReader(open(path, encoding="utf-8")))
        names = list(rows[0].keys())
        names += [n for n in ("no_load_torque_nm", "no_load_torque_speed_rad_s") if n not in names]
        for r in rows:
            r["no_load_torque_nm"], r["no_load_torque_speed_rad_s"] = no_load_for(series, r["size"], r["ratio"])
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=names, lineterminator="\n")
            w.writeheader()
            w.writerows(rows)
        print(f"{series}: {sum(1 for r in rows if r['no_load_torque_nm'])} of {len(rows)} rows with a no-load torque")


def main():
    args = [a for a in sys.argv[1:] if a != "--apply"]
    if len(args) != 1:
        sys.exit("usage: extract_harmonicdrive_no_load.py <Harmonic_Drive_Gears_EN_1053522.pdf> [--apply]")
    rows = readings(args[0])
    with open(READINGS, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=HEADER, lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    print(f"{len(rows)} readings -> {READINGS.name}")
    if "--apply" in sys.argv:
        apply(READINGS.parent.parent / "harmonicdrive")


if __name__ == "__main__":
    main()
