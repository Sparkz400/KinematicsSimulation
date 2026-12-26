"""Extracts optibelt's ZRS HTD timing belt pulleys for plain bore, profiles 5M and 8M, into
catalog/optibelt/timing_pulleys.csv.

    pdftotext -table -enc UTF-8 A700000008428855.pdf zrs.txt      (xpdf 4.x)
    python tools/catalog.py extract optibelt_zrs zrs.txt

One line per pulley: description (teeth, profile, belt width), teeth, type, material, then lengths in mm and the weight.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cataloglib.extraction import lines, write  # noqa: E402
from cataloglib.units import to_si  # noqa: E402

MATERIAL = {"ST": "steel", "AL": "aluminium", "GG": "cast iron"}
COLUMNS = {"5": ["dp", "de", "df", "di", "f", "l", "dm", "bore", "largest", "m"], "8": ["dp", "de", "df", "f", "l", "dm", "di", "bore", "largest", "m"]}


def main(document, out_dir):
    rows = []
    for line in lines(document):
        t = line.split()
        if len(t) < 6 or t[1:2] not in (["5M"], ["8M"]) or t[3] != t[0]:
            continue
        teeth, profile, width, _, kind, material, *values = t
        pitch = profile[0]
        if len(values) == 9:        # 56-8M-85: the rim's inner diameter is left blank, a full pulley
            values.insert(6, "-")
        if len(values) != 10:
            raise ValueError(line)
        v = {name: "" if value == "-" else value.rstrip(".") for name, value in zip(COLUMNS[pitch], values)}

        def mm(name):
            return to_si(v[name], "milli")

        rows.append({"part_number": f"ZRS-{teeth}-{profile}-{width.rstrip('*')}", "vendor": "optibelt", "series": "ZRS HTD", "profile": profile,
                     "tooth_pitch_m": to_si(pitch, "milli"), "teeth": teeth, "belt_width_m": to_si(width.rstrip("*"), "milli"),
                     "form": kind, "material": MATERIAL[material], "pitch_diameter_m": mm("dp"), "outside_diameter_m": mm("de"),
                     "flange_diameter_m": mm("df"), "rim_inner_diameter_m": mm("di"), "face_width_m": mm("f"), "length_m": mm("l"),
                     "hub_diameter_m": mm("dm"), "pilot_bore_m": mm("bore"), "bore_max_m": mm("largest"), "mass_kg": v["m"]})
    count = {p: sum(r["profile"] == p for r in rows) for p in ("5M", "8M")}
    if count["5M"] != 3 * 19:
        raise ValueError(f"{count}")
    write(Path(out_dir) / "timing_pulleys.csv", rows)


if __name__ == "__main__":
    main(*sys.argv[1:3])
