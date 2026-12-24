"""Extracts ACE's self-compensating industrial shock absorbers MC33 to MC64 (their data sheet, issue 08.2016) into
catalog/ace/shock_absorbers.csv: the stroke from the table "Dimensions", the rest from the table "Performance".

    pdftotext -table -enc UTF-8 ft_mc33-a-mc64.pdf mc.txt      (xpdf 4.x)
    python tools/catalog.py extract ace_absorbers mc.txt
"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cataloglib.extraction import lines, write  # noqa: E402
from cataloglib.units import to_si  # noqa: E402


def main(text_file, out_dir):
    text = lines(text_file)
    stroke = {m.group(1): m.group(2) for m in (re.search(r"\b(MC\d+EUM) +([\d.]+) +\d+", line) for line in text) if m}
    rows = []
    for line in text:
        m = re.search(r"\b(MC\d+EUM)-(\d) +(.*)", line)
        if not m or len(m.group(3).split()) < 9:
            continue
        w3, w4, _tank, _oil, least, most, hardness, low, high = m.group(3).replace(",", "").split()[:9]
        if hardness != f"-{m.group(2)}":
            raise ValueError(f"{m.group(0)}: hardness {hardness}")
        rows.append({"part_number": f"{m.group(1)}-{m.group(2)}", "vendor": "ace", "stroke_m": to_si(stroke[m.group(1)], "milli"),
                     "energy_per_stroke_j": w3, "energy_per_hour_j": w4, "min_effective_mass_kg": least,
                     "max_effective_mass_kg": most, "return_force_min_n": low, "return_force_max_n": high})
    if len(rows) != 40:
        raise ValueError(f"{len(rows)} absorbers, expected 40")
    write(Path(out_dir) / "shock_absorbers.csv", rows)


if __name__ == "__main__":
    main(*sys.argv[1:3])
