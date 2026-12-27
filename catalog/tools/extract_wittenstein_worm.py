"""Extracts the WITTENSTEIN alpha worm gearboxes VH+, VS+ and VT+ (V-Drive Advanced, MF, 1- and 2-stage) into
catalog/wittenstein/worm_gearboxes.csv.

From WITTENSTEIN's download centre (https://www.wittenstein-group.com/en-us/services/downloads, search "VH+"):
"Technical data / Dimension sheets VH+ / VS+ / VT+" (ALPHA-ADVANCED-LINE-VH-VS-VT.PDF), then:

    pdftotext -table -enc UTF-8 ALPHA-ADVANCED-LINE-VH-VS-VT.PDF worm.txt      (xpdf 4.x)
    python tools/catalog.py extract wittenstein_worm worm.txt

One page per series and size with 13 ratios; a value printed once holds for all, one printed twice for the 1-stage and the
2-stage ones. The rows in inch units check the torques and the inertia.
"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cataloglib.extraction import after, lines, write  # noqa: E402
from cataloglib.units import to_si  # noqa: E402

RATIOS = "4 7 10 16 28 40 50 70 100 140 200 280 400".split()
SINGLE = 6      # of them 1-stage
IN_LB, KGCM2 = 8.850745793, 1.129848290     # 1 N m in in lb; 1e-3 in lb s2 in kg cm2


def values(line):
    """The numbers (and "-") a line ends with."""
    out = []
    for token in reversed(line.replace(",", ".").split()):
        if not re.fullmatch(r"\d+(\.\d+)?|-", token):
            break
        out.insert(0, token)
    return out


def spread(found, where):
    if len(found) == 2:
        return [found[0]] * SINGLE + [found[1]] * (len(RATIOS) - SINGLE)
    if len(found) == 1:
        return found * len(RATIOS)
    if len(found) != len(RATIOS):
        raise ValueError(f"{where}: {found}")
    return found


def block(series, size, text):
    name = f"{series}{size}MF"

    def get(label, imperial=0.0, optional=False):
        at = next((i for i, line in enumerate(text) if line.startswith(label)), None)
        if at is None and optional:
            return [""] * len(RATIOS)
        found = spread(values(text[at]), f"{name} {label}")
        if imperial:
            other = spread(values(next(line for line in text[at + 1:] if "in.lb" in line)), f"{name} {label} in.lb")
            for a, b in zip(found, other):
                if abs(float(a) * imperial - float(b)) > 0.06 * imperial + 0.01 * float(b) + 0.5 * (float(a) >= 10):
                    print(f"warning: {name} {label}: {a} N m but {b} in.lb", file=sys.stderr)
        return found

    if values(text[after(text, "^Ratio")]) != RATIOS:
        raise ValueError(f"{name}: ratios")
    # "≤ 3" for the ratio 4, then "Standard ≤ 3 / Reduced ≤ 2" to 40 and "Standard ≤ 4 / Reduced ≤ 3" for 2 stages.
    play = re.findall(r"≤ *(\d)", text[after(text, "^Max. backlash")])
    if len(play) != 5:
        raise ValueError(f"{name}: backlash {play}")
    standard = [play[0]] + [play[1]] * (SINGLE - 1) + [play[3]] * (len(RATIOS) - SINGLE)
    reduced = [""] + [play[2]] * (SINGLE - 1) + [play[4]] * (len(RATIOS) - SINGLE)
    if "at n1= 500 rpm" not in text[after(text, "^Max. torque") + 1]:
        raise ValueError(f"{name}: the speed of the torque")
    column = {
        "max_output_torque_nm": get("Max. torque", IN_LB),
        "constant_backlash_output_torque_nm": get("Torque for constant", IN_LB),
        "emergency_stop_output_torque_nm": get("Emergency stop", IN_LB),
        "rated_input_speed_rad_s": [to_si(v, "rpm") for v in get("Permitted average")],
        "max_input_speed_rad_s": [to_si(v, "rpm") for v in get("Max. input speed")],
        "no_load_torque_nm": get("Mean no load", IN_LB),
        "no_load_torque_speed_rad_s": [to_si("3000", "rpm")] * len(RATIOS),
        "backlash_rad": [to_si(v, "arcmin") for v in standard],
        "backlash_reduced_rad": [to_si(v, "arcmin") for v in reduced],
        "torsional_stiffness_nm_rad": [to_si(v, "per_arcmin") for v in get("Torsional rigidity")],
        "max_axial_force_n": get("Max. axial force"),
        "max_radial_force_n": get("Max. lateral force", optional=True),
        "max_tilting_moment_nm": get("Max. tilting moment"),
        "efficiency_full_load": [to_si(v, "percent") for v in get("Efficiency at full load")],
        "efficiency_input_speed_rad_s": [to_si("500", "rpm")] * len(RATIOS),
        "mass_kg": get("Weight"),
    }
    rows = []
    for i, line in enumerate(text):
        m = re.search(r"\b([A-Z])\s+(\d{2})\s+J1\s+kgcm²", line)
        if not m:
            continue
        inertia = spread(values(line), f"{name} hub {m[1]}")
        other = spread(values(next(line for line in text[i + 1:] if "in.lb.s2" in line)), f"{name} hub {m[1]} in.lb.s2")
        for k, (a, b) in enumerate(zip(inertia, other)):
            if a == "-":
                continue
            if abs(float(a) - float(b) * KGCM2) > 0.06 * float(a) + 0.011:
                print(f"warning: {name} hub {m[1]} ratio {RATIOS[k]}: J1 {a} kg cm2 but {b} 1e-3 in lb s2", file=sys.stderr)
            rows.append({"series": series, "size": name, "motor_frame": m[2], "clamping_hub_diameter_m": to_si(m[2], "milli"),
                         "stages": "1" if k < SINGLE else "2", "ratio": RATIOS[k], **{c: v[k] for c, v in column.items()},
                         "inertia_at_input_kgm2": to_si(a, "kgcm2")})
    return rows


def main(document, out_dir):
    text = [line.lstrip("\f") for line in lines(document)]
    heads = [i for i, line in enumerate(text) if re.match(r"V[HST]\+ \d{3} MF\s+1-\s/\s2-stage", line)]
    if len(heads) != 13:
        raise ValueError(f"{len(heads)} tables, expected 13")
    rows = []
    for start, end in zip(heads, [*heads[1:], len(text)]):
        rows += block(*text[start].split()[:2], text[start:end])
    write(Path(out_dir) / "worm_gearboxes.csv", rows)


if __name__ == "__main__":
    main(*sys.argv[1:3])
