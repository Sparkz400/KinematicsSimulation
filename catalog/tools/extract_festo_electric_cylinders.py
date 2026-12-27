"""Extracts Festo's electric cylinders ESBF (2025/11) and EPCC (2025/09) into catalog/festo/electric_cylinders.csv.

    pdftotext -table -enc UTF-8 ESBF_EN.PDF esbf.txt      (xpdf 4.x; EPCC_EN.PDF alike)
    python tools/catalog.py extract festo_electric_cylinders esbf.txt epcc.txt

ESBF: the tables "Mechanical data", "Weight" and "Mass moment of inertia" for ball screw and lead screw. EPCC: the same data
in one table per kind. A value printed once per size holds for each of its pitches.
"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cataloglib.extraction import after, cells, lines, write  # noqa: E402
from cataloglib.units import to_si  # noqa: E402


def plain(cell):
    """The number of a cell without its unit, sign of tolerance or thousands comma."""
    return re.match(r"[<±\s]*([\d.,]+)", cell)[1].replace(",", "")


def pitches(text, start):
    """(size, pitch) per column of the table whose "Size" line is `start`: pitches rise within a size."""
    sizes, steps = cells(text[start])[1:], [plain(c) for c in cells(text[start + 1]) if re.match(r"\d", c)]
    out, k = [], -1
    for i, p in enumerate(steps):
        if i == 0 or float(p) <= float(steps[i - 1]) or len(steps) == len(sizes):
            k += 1
        out.append((sizes[k], p))
    if k + 1 != len(sizes):
        raise ValueError(f"sizes {sizes} for pitches {steps}")
    return out


def spread(values, columns):
    """One value per column from one per column, per size or per table."""
    sizes = list(dict.fromkeys(s for s, _ in columns))
    if len(values) == len(columns):
        return values
    if len(values) == len(sizes):
        return [values[sizes.index(s)] for s, _ in columns]
    if len(values) == 1:
        return values * len(columns)
    raise ValueError(f"{values} for {columns}")


def row_values(line):
    """The values of a line: its cells after the label and the unit in brackets."""
    return [plain(c) for c in cells(line)[1:] if re.match(r"[<±]?\s*\d", c)]


def record(series, screw, size, pitch, v):
    name = f"ESBF-{'BS' if screw == 'ball' else 'LS'}-{size}-{pitch}P" if series == "ESBF" else f"EPCC-BS-{size}-{pitch}P"
    return {"part_number": name, "vendor": "festo", "series": series, "size": size, "screw": screw,
            "lead_m": to_si(pitch, "milli"), "screw_diameter_m": to_si(v["diameter"], "milli"),
            "stroke_min_m": to_si(v["stroke"][0], "milli"), "stroke_max_m": to_si(v["stroke"][1], "milli"),
            "max_force_n": v["force"], "max_input_torque_nm": v["torque"], "max_shaft_radial_force_n": v["radial"],
            "max_speed_m_s": v["speed"], "max_speed_longest_stroke_m_s": v.get("slow", ""),
            "max_input_speed_rad_s": to_si(v["rpm"], "rpm"), "max_acceleration_m_s2": v["acceleration"],
            "backlash_m": to_si(v["backlash"], "milli"), "repeatability_m": to_si(v["repeat"], "milli"),
            "no_load_torque_nm": v["drag"], "no_load_torque_speed_rad_s": to_si("200", "rpm"),
            "mass_at_zero_stroke_kg": to_si(v["m0"], "milli"), "mass_per_stroke_kg_m": to_si(to_si(v["m10"], "milli"), "centi_inverse"),
            "moved_mass_at_zero_stroke_kg": to_si(v["mb0"], "milli"),
            "moved_mass_per_stroke_kg_m": to_si(to_si(v["mb10"], "milli"), "centi_inverse"),
            "inertia_at_zero_stroke_kgm2": to_si(v["j0"], "kgcm2"), "inertia_per_stroke_kgm2_m": to_si(v["jh"], "kgcm2"),
            "inertia_per_payload_m2": to_si(v["jl"], "kgcm2")}


def esbf(text):
    mech = [("diameter", "Spindle diameter"), ("force", "Max. cylinder force"), ("torque", "Max. driving torque"),
            ("radial", "Max. radial force"), ("speed", "Max. speed"), ("rpm", "Max. rotational speed"),
            ("acceleration", "Max. acceleration"), ("backlash", "Reversing backlash"), ("repeat", "Repetition accuracy"),
            ("drag", "No-load driving torque")]
    weight = [("m0", "Basic weight"), ("m10", "Additional weight"), ("mb0", "Moving mass mb0"), ("mb10", "Moving mass mb10")]
    turn = [("j0", "J0 with"), ("jh", "JH per"), ("jl", "JL per")]
    strokes = [re.findall(r"(\d+) \.\.\. (\d+)", text[after(text, r"^Working stroke")])]
    size_line = after(text, r"^Size", after(text, r"^General technical data"))
    strokes = dict(zip(cells(text[size_line])[1:], strokes[0]))
    rows = []
    for screw, title in (("ball", "Ball +screw"), ("lead", "Lead +screw")):
        values = {}

        def table(start, labels, end, pitched):
            columns = pitches(text, start) if pitched else [(s, p) for s in cells(text[start])[1:] for q, p in values if q == s]
            for key, label in labels:
                found = [i for i in range(start, end) if text[i].startswith(label)]
                read = row_values(text[found[0]])
                if key == "repeat" and len(read) == 2:      # ESBF-63, and one cell for the 80 and the 100
                    read = [read[0], read[1], read[1]]
                for column, value in zip(columns, spread(read, columns)):
                    values.setdefault(column, {})[key] = value

        start = after(text, rf"^Mechanical data – {title}")
        end = after(text, r"^1\) ", start)
        for i in [i for i in range(start, end) if text[i].startswith("Size")]:
            table(i, mech, end, True)
        start = after(text, rf"^Weight \[g\] – {title}")
        table(start + 1, weight, start + 6, False)
        start = after(text, rf"^Mass moment of inertia +– +{title}")
        end = next((i for i in range(start + 1, len(text)) if text[i].startswith(("Mass moment", "The mass"))), len(text))
        for i in [i for i in range(start, end) if text[i].startswith("Size")]:
            table(i, turn, end, True)
        for (size, pitch), v in values.items():
            v["force"], v["stroke"] = to_si(v["force"], "kilo"), strokes[size]
            rows.append(record("ESBF", screw, size, pitch, v))
    if len(rows) != 17 + 3:
        raise ValueError(f"{len(rows)} ESBF, expected 20")
    return rows


def epcc(text):
    start = after(text, r"^Mechanical data")
    columns = pitches(text, start + 1)
    strokes = re.findall(r"(\d+) \.\.\. (\d+) mm", text[after(text, r"^Stroke  ")])
    strokes = dict(zip(("25", "32", "45", "60"), [strokes[0], *strokes]))      # the first is printed once for 25 and 32

    def get(label, begin=start):
        return spread(row_values(text[after(text, label, begin)]), columns)

    speed = [re.findall(r"[\d.]+(?= \.\.\.|$)|[\d.]+", c) for c in cells(text[after(text, r"^Max. speed", start)])[1:]]
    w, j = after(text, r"^Weight", start), after(text, r"^Mass moments of inertia")
    data = {"diameter": get(r"^Spindle diameter"), "force": get(r"^Max. feed force"), "radial": get(r"^Max. radial force"),
            "torque": get(r"^Max. drive torque"), "drag": get(r"^Frictional torque"), "acceleration": get(r"^Max. acceleration"),
            "rpm": get(r"^Max. rotational"), "repeat": get(r"^Repetition"),
            "backlash": [to_si(b, "milli") for b in get(r"^Reversing backlash")],
            "m0": get(r"^Basic weight", w), "m10": get(r"^Additional weight", w), "mb0": get(r"^Moving mass", w),
            "mb10": get(r"^Additional moving", w),
            "j0": get(r"^Mass moment of inertia JO", j), "jh": get(r"^Mass moment of inertia JH", j),
            "jl": get(r"^Mass moment of inertia JL", j)}
    rows = []
    for i, (size, pitch) in enumerate(columns):
        v = {key: values[i] for key, values in data.items()}
        v["speed"], v["slow"] = speed[i][-1], speed[i][0] if len(speed[i]) > 1 else ""
        v["stroke"] = strokes[size]
        rows.append(record("EPCC", "ball", size, pitch, v))
    if len(rows) != 8:
        raise ValueError(f"{len(rows)} EPCC, expected 8")
    return rows


def main(esbf_text, out_dir, epcc_text):
    write(Path(out_dir) / "electric_cylinders.csv", esbf(lines(esbf_text)) + epcc(lines(epcc_text)))


if __name__ == "__main__":
    main(*sys.argv[1:4])
