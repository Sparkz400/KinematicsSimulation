"""Extracts the shaft couplings ROBA-DS (disk pack) and ROBA-ES (elastomer) and the spring applied brakes ROBA-stop-M of
Chr. Mayr into catalog/mayr/couplings.csv and catalog/mayr/holding_brakes.csv.

    pdftotext -table -enc UTF-8 k_950_v17_en_30_06_2021.pdf k950.txt      (xpdf 4.x; the other two alike)
    python tools/catalog.py extract mayr k950.txt k940.txt k891.txt

ROBA-DS: K.950, pages 8 (sizes 3 to 15, clamping hubs, type 950.440) and 14 (sizes 16 to 160, disk pack HT, key hubs, type
952.000). ROBA-ES: K.940, pages 10 (clamping hubs, type 940._00._) and 24 (torques and spring rigidity per hardness).
ROBA-stop-M: K.891, pages 4, 7 and 8 (tables 1 to 5) and 12 (table 6). A row without one value per size stops the script.
"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cataloglib.extraction import after, lines, number, write  # noqa: E402
from cataloglib.units import to_si  # noqa: E402

HARDNESS = ["80 Sh A", "92 Sh A", "98 Sh A", "64 Sh D", "72 Sh D"]


def values(line, count, what):
    """The last `count` values of a line; what stands before them must not be one more value."""
    tokens = line.split()
    found = tokens[-count:]
    if len(tokens) < count or not all(re.fullmatch(r"[\d.]+|-", t) for t in found) or re.fullmatch(r"[\d.]+", "".join(tokens[-count - 1:-count])):
        raise ValueError(f"{what}: no {count} values in {line.strip()!r}")
    return ["" if t == "-" else number(t) for t in found]


def row_of(text, start, pattern, count):
    return values(text[after(text, pattern, start)], count, pattern)


def disk_couplings(text):
    rows = []
    for kind, sizes, hub in [("950.440", ["3", "6", "10", "15"], "Clamping hub"), ("952.000", ["16", "25", "40", "64", "100", "160"], "Hub")]:
        start, n = after(text, rf"Type {re.escape(kind)}\s*$"), len(sizes)
        get = lambda pattern: row_of(text, start, pattern, n)
        torque, peak, wechsel = get(r"Nominal torque 1\)"), get(r"Peak torque 2\)"), get(r"Alternating torque") if n == 4 else [""] * n
        diameter, speed = get(r"^\s*Outer diameter"), get(r"Maximum speed")
        low, high = get(r"Minimum hub bore"), get(r"Maximum hub bore")
        stiffness = get(r"disk\s+pack\s+CT LP")
        # Two tables with the same row names: the moments of inertia, then the weights.
        inertia = after(text, r"Mass moments\s+of inertia J|Mass moments of inertia\s+J", start)
        weights = after(text, r"Weights \[kg\]", inertia)
        disk_j, hub_j = row_of(text, inertia, r"Disk pack 1\d\)", n), row_of(text, inertia, rf"{hub} 1\d\)", n)
        disk_m, hub_m = row_of(text, weights, r"Disk pack 1\d\)", n), row_of(text, weights, rf"{hub} 1\d\)", n)
        for i, size in enumerate(sizes):
            rows.append(coupling(f"ROBA-DS-{size}", "ROBA-DS", kind, size, "disk pack" + (" HT" if n == 6 else ""), torque[i], peak[i], wechsel[i],
                                 to_si(stiffness[i], "kilo"), "", hub_j[i], disk_j[i], "", hub_m[i], disk_m[i], "",
                                 speed[i], low[i], high[i], diameter[i]))
    return rows


def coupling(part, series, kind, size, element, torque, peak, alternating, static, dynamic, hub_j, element_j, total_j, hub_m, element_m, total_m,
             speed, low, high, diameter):
    return {"part_number": part, "vendor": "mayr", "series": series, "type": kind, "size": size, "element": element, "rated_torque_nm": torque,
            "max_torque_nm": peak, "alternating_torque_nm": alternating, "torsional_stiffness_nm_rad": static,
            "dynamic_torsional_stiffness_nm_rad": dynamic, "hub_inertia_kgm2": to_si(hub_j, "milli"),
            "element_inertia_kgm2": to_si(element_j, "milli"), "inertia_kgm2": to_si(total_j, "milli"), "hub_mass_kg": hub_m,
            "element_mass_kg": element_m, "mass_kg": total_m, "max_speed_rad_s": to_si(speed, "rpm"),
            "bore_min_m": to_si(low, "milli"), "bore_max_m": to_si(high, "milli"), "outside_diameter_m": to_si(diameter, "milli")}


def elastomer_couplings(text):
    sizes = ["14", "19", "24", "28", "38", "42", "48", "55", "65"]
    start, n = after(text, r"Type\s+940\._ 00\._"), 9
    low, high = row_of(text, start, r"Minimum hub bore", n), row_of(text, start, r"Maximum hub bore", n)
    speed = row_of(text, start, r"Maximum speed", n)
    weights = after(text, r"Weights \[kg\]", start)
    j = [row_of(text, start, p, n) for p in (r"Clamping hub ", r"Elastomeric element ", r"Single-joint short")]
    m = [row_of(text, weights, p, n) for p in (r"Clamping hub ", r"Elastomeric element ", r"Single-joint short")]
    torques = after(text, r"^\s*Torques\s*$", after(text, r"Technical Explanations", weights))
    spring = after(text, r"Spring Rigidity 1\)", torques)
    rows = []
    for i, size in enumerate(sizes):
        t = row_of(text[:spring], torques, rf"^\s*{size}\s+\d", 11)[1:]
        # static CT of five hardnesses, dynamic of five, the sleeve's, radial of five
        c = row_of([re.sub(r"(\d{6})(\d{6})", r"\1 \2", line) for line in text], spring, rf"^\s*{size}\s+\d", 17)[1:]
        for k, hardness in enumerate(HARDNESS):
            if not t[2 * k]:
                continue
            rows.append(coupling(f"ROBA-ES-{size}-{hardness.replace(' ', '')[:2]}Sh{hardness[-1]}", "ROBA-ES", "940.00", size, hardness, t[2 * k], t[2 * k + 1], "", c[k], c[5 + k],
                                 j[0][i], j[1][i], j[2][i], m[0][i], m[1][i], m[2][i], speed[i], low[i], high[i], ""))
    return rows


def brakes(text):
    sizes = ["2", "4", "8", "16", "32", "60", "100", "150", "250", "500", "1000"]
    n = len(sizes)
    start = after(text, r"^\s*Technical Data\s+Size")
    clean = [re.sub(r"\s\d\)", "", line) for line in text]          # footnote marks 4) 10) behind a value
    clean = [line.replace("250010)", "2500") for line in clean]      # "2500" with the footnote 10) run into it
    get = lambda pattern, at=start: row_of(clean, at, pattern, n)
    power, mass = get(r"Electrical power"), get(r"^\s*Weight ")
    holding_speed = get(r"Holding brake\s+nmax")
    standard_speed = get(r"Standard brake\s+nmax")
    holding, standard = get(r"Type 891\.1_ _\._\s+MN"), get(r"Type 891\.0_ _\._\s+MN")
    inertia = get(r"Type 891\.0_ _\._ \(Metal\s+rotor\)")
    switching = after(clean, r"^Switching times")
    connection, separation = get(r"Connection time\s+DC-side", switching), row_of([re.sub(r"(\d) 3\)|(\d)\s*3\)$", r"\1\2", l) for l in text],
                                                                                 after(text, r"^Switching times"), r"Separation time 2\)", n)
    rows = []
    for kind, torque, speed in [("891.10", holding, holding_speed), ("891.01", standard, standard_speed)]:
        for i, size in enumerate(sizes):
            rows.append({"part_number": f"ROBA-stop-M-{size}-{kind}", "vendor": "mayr", "series": "ROBA-stop-M", "type": kind, "size": size,
                         "kind": "holding brake" if kind == "891.10" else "standard brake", "holding_torque_nm": torque[i],
                         "torque_tolerance_low": "-0.2", "torque_tolerance_high": "0.4", "power_w": power[i],
                         "max_speed_rad_s": to_si(speed[i], "rpm"), "inertia_kgm2": to_si(inertia[i], "kgcm2"), "mass_kg": mass[i],
                         "engage_delay_s": to_si(connection[i], "milli") if kind == "891.01" else "",
                         # Footnote 2 of table 6: a holding brake separates 1.4 times as long.
                         "release_delay_s": to_si(separation[i] if kind == "891.01" else str(round(1.4 * float(separation[i]), 1)), "milli")})
    return rows


def main(k950, out_dir, k940, k891):
    out = Path(out_dir)
    write(out / "couplings.csv", disk_couplings(lines(k950)) + elastomer_couplings(lines(k940)))
    write(out / "holding_brakes.csv", brakes(lines(k891)))


if __name__ == "__main__":
    main(*sys.argv[1:5])
