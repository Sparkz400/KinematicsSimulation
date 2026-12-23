"""Extracts the roller chains to ISO 606 (DIN 8187, BS series; simplex, duplex and triplex) from the iwis ELITE
catalogue pages 26 to 28 into catalog/iwis/roller_chains.csv.

    pdftotext -table -enc UTF-8 Roller-Chains---BS.pdf bs.txt      (xpdf 4.x)
    python tools/catalog.py extract iwis_chains bs.txt

A chain's line has 13 values after its name (14 with the transverse pitch of duplex and triplex, and a footnote "1" for
the straight side plates of the 06B); a line with another number stops the script.
"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cataloglib.extraction import lines, number, write  # noqa: E402
from cataloglib.units import to_si  # noqa: E402


def main(text_file, out_dir):
    rows = []
    for line in lines(text_file):
        m = re.match(r"^\s*(\d\dB-([123]))( 1)?\s+(.*)$", line)
        if not m:
            continue
        name, strands, values = m.group(1), int(m.group(2)), m.group(4).split()
        if len(values) != (13 if strands == 1 else 14):
            raise ValueError(f"{name}: {len(values)} values")
        p, b1, d1, d2, _b4, _b7, _b2, _plates, h2 = values[:9]
        rest = values[9:]
        pt = "" if strands == 1 else rest.pop(0)
        fu, fb, q, f = rest
        mm = lambda v: to_si(number(v), "milli")
        rows.append({"part_number": name, "vendor": "iwis", "series": "ELITE", "strands": strands, "pitch_m": mm(p),
                     "inner_width_m": mm(b1), "roller_diameter_m": mm(d1), "pin_diameter_m": mm(d2),
                     "plate_height_m": mm(h2), "transverse_pitch_m": mm(pt) if pt else "",
                     "min_tensile_strength_n": to_si(number(fu), "kilo"), "mean_tensile_strength_n": to_si(number(fb), "kilo"),
                     "mass_kg_m": number(q), "bearing_area_m2": to_si(number(f), "square_centi")})
    if [sum(r["strands"] == s for r in rows) for s in (1, 2, 3)] != [16, 16, 15]:
        raise ValueError(f"{len(rows)} chains, expected 16 simplex, 16 duplex, 15 triplex")
    write(Path(out_dir) / "roller_chains.csv", rows)


if __name__ == "__main__":
    main(*sys.argv[1:3])
