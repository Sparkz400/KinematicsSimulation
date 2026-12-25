"""igus cable chains (e-chains), series E2 micro, E2 mini and E2/000, from the catalogue "E2 Micro, Mini, E2000" of 2025
into catalog/igus/cable_chains.csv: one row per chain and bend radius, the number as it is ordered ("04.10.028.0").

    pdftotext -table -enc UTF-8 E2-Micro_Mini_E2000-2025.pdf e2.txt      (xpdf 4.x)
    python tools/catalog.py extract igus_chains e2.txt
"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cataloglib.extraction import lines, write  # noqa: E402
from cataloglib.units import to_si  # noqa: E402

SERIES = r"(?:B?\d{2,4}i?|F17)"
PART = re.compile(rf"\b({SERIES}(?:\.\d+)?)\.R\.0(?![.\w])")
PAREN = re.compile(r"\(([\d.]+)\)")
WEIGHT = re.compile(r"≈ *[\d.]+ *\(([\d.]+)\)")
RADIUS = re.compile(r"\( ?(\d{3})\*?\)")


def main(text_file, out_dir):
    out, waiting = [], []
    for line in lines(text_file):
        line = line.replace("B(8a0)", "(80)")     # the 11.080: a letter of the drawing lies over the number
        parts, weights = PART.findall(line), WEIGHT.findall(line)
        if parts and weights:
            head = line[:line.index("≈")]
            sizes = [s for s in PAREN.findall(head) if not re.fullmatch(r"0\d\d|1\d\d", s) or "|" not in head]
            radii = RADIUS.findall(head) if "|" in head else []
            inner, outer = (s for s in sizes[:2])
            for k, part in enumerate(parts):
                waiting.append((part, inner, outer, weights[min(k, len(weights) - 1)], radii))
            continue
        # What follows the rows of a page: its bend radii, the pitch and the fill weight the clearance height is given for.
        if not waiting:
            continue
        if m := re.search(r"Pitch per link.*?\((?:mm[^)]*)\).*?\(([\d.]+)\)", line):
            pitch = m.group(1)
        if re.match(r" *R {2,}|R in\. \(mm\)", line) and RADIUS.search(line):
            shared = RADIUS.findall(line)
        if m := re.search(r"\(([\d.]+) *kg/m *\) *fill", re.sub(r" +", " ", line)):
            for part, inner, outer, mass, radii in waiting:
                for r in radii or shared:
                    out.append({"part_number": f"{part}.{r}.0", "vendor": "igus", "series": part.split(".")[0],
                                "inner_width_m": to_si(inner, "milli"), "outer_width_m": to_si(outer, "milli"),
                                "bend_radius_m": to_si(str(int(r)), "milli"), "pitch_m": to_si(pitch, "milli"),
                                "mass_kg_m": mass, "clearance_fill_kg_m": m.group(1)})
            waiting = []
    if waiting:
        raise ValueError(f"no fill weight after {waiting[0][0]}")
    if len(out) != 1387:
        raise ValueError(f"{len(out)} rows, expected 1387")
    write(Path(out_dir) / "cable_chains.csv", out)


if __name__ == "__main__":
    main(*sys.argv[1:3])
