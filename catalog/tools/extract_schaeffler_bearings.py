"""Extracts the single row deep groove ball bearings with a bore of 10 to 80 mm from the Schaeffler catalogue "Rolling
Bearings" HR 1 (03, 2025-02) into catalog/schaeffler/deep_groove_bearings.csv.

    pdftotext -table -enc UTF-8 hr1_de_en.pdf hr1.txt      (xpdf 4.x)
    python tools/catalog.py extract schaeffler_bearings hr1.txt

A bearing's line has D, B, Cr, C0r, Cur, limiting speed, speed rating, f0, mass and designation; d stands on the first
line of a page only and is the heading's "d = 20 - 20 mm" otherwise. A dash is an empty field.
"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cataloglib.extraction import after, cells, lines, write  # noqa: E402
from cataloglib.units import to_si  # noqa: E402

NAME = re.compile(r"^(6\d{4}|6\d{3}|16\d{3})(-[A-Z0-9-]+)?$")


def plain(text):
    return "" if text in ("–", "-") else text.replace(" ", "").replace(",", ".")


def main(text_file, out_dir):
    text = lines(text_file)
    first = after(text, r"^\s*Single row(\s{3}|$)")
    text = text[first:after(text, r"^\s*Double row(\s{3}|$)", first)]
    rows, bore, on = [], None, False
    for line in text:
        if re.search(r"Main dimensions\s+Basic load ratings", line):
            on = True
        elif re.search(r"^\s*(Dimensions|medias)\b", line):
            on = False
        if not on:
            continue
        c = cells(line)
        name = NAME.match(c[-1].replace(" ", "")) if c else None
        if not name:
            continue
        if len(c) == 11:
            bore = c.pop(0)
        if len(c) != 10 or bore is None:
            raise ValueError(f"{len(c)} values in {line.strip()!r}")
        d, big, width, cr, c0r, cur, limit, rating, f0, mass, part = [plain(v) for v in [bore] + c]
        if not 10 <= float(d) <= 80:
            continue
        rows.append({"part_number": part, "vendor": "schaeffler", "kind": "deep groove ball bearing single row",
                     "bore_m": to_si(d, "milli"), "outside_diameter_m": to_si(big, "milli"), "width_m": to_si(width, "milli"),
                     "dynamic_load_rating_n": cr, "static_load_rating_n": c0r, "fatigue_load_limit_n": cur,
                     "limiting_speed_rad_s": to_si(limit, "rpm"), "reference_speed_rad_s": to_si(rating, "rpm"),
                     "calculation_factor_f0": f0, "mass_kg": mass})
    write(Path(out_dir) / "deep_groove_bearings.csv", rows)


if __name__ == "__main__":
    main(*sys.argv[1:3])
