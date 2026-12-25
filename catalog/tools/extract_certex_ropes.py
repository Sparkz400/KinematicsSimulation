"""Extracts Certex' steel wire ropes to EN 12385-4 from their product sheets into catalog/certex/wire_ropes.csv: diameter,
rope grade, least breaking force, steel area and weight.

    pdftotext -table -enc UTF-8 525757.pdf 525757.txt      (xpdf 4.x; one text file per sheet)
    python tools/catalog.py extract certex_ropes <folder of the text files>

A rope offered in both lays has one row, that of the right-hand lay (sZ): every value is the same.
"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cataloglib.extraction import lines, write  # noqa: E402
from cataloglib.units import to_si  # noqa: E402

# The sheet, how its ropes are named here, and the construction it prints.
SHEETS = [("525706", "S14", "6x19M-FC"), ("525757", "S33", "6x19M-WSC"), ("525727", "S16", "6x36WS-FC"),
          ("542196", "S65", "6x36WS-IWRC"), ("592008", "SS", "6x7-WSC")]
ROW = re.compile(r"^ *(\d{15}) +([\d.]+) +([\d,]+) +(Galvanized|Stainless) +(\w\w) +([\d.,]+) +([\d.,]+) +\S+ +([\d.,]+) *$")


def main(folder, out_dir):
    rows = []
    for sheet, series, construction in SHEETS:
        text = lines(Path(folder) / f"{sheet}.txt")
        if not any(construction in line for line in text) or not any("EN 12385-4" in line for line in text):
            raise ValueError(f"{sheet}: not {construction} to EN 12385-4")
        seen = len(rows)
        for m in filter(None, map(ROW.match, text)):
            code, d, grade, finish, lay, breaking, area, mass = (v.replace(",", "") for v in m.groups())
            if lay != "sZ":
                continue
            rows.append({"part_number": f"{series}-{d}-{grade}", "vendor": "certex", "order_code": code, "construction": construction,
                         "core": "fibre" if construction.endswith("-FC") else "steel", "finish": finish.lower(),
                         "diameter_m": to_si(d, "milli"), "rope_grade_pa": to_si(to_si(grade, "kilo"), "kilo"),
                         "min_breaking_force_n": to_si(breaking, "kilo"), "metallic_area_m2": to_si(to_si(area, "milli"), "milli"),
                         "mass_kg_m": to_si(mass, "percent"), "source": f"certex_{sheet}"})
        if len(rows) == seen:
            raise ValueError(f"{sheet}: no rows")
    write(Path(out_dir) / "wire_ropes.csv", rows)


if __name__ == "__main__":
    main(*sys.argv[1:3])
