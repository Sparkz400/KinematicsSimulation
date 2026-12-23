"""Extracts aluminium construction profiles (area, second moments, section moduli, mass per metre):

- rexroth/strut_profiles.csv: Bosch Rexroth, Aluminum Structural Framing System 9.0, R999001283 (2020-09), the table "Technical
  data - profiles", pages 2-3 to 2-6.
  https://apps.boschrexroth.com/DCUS/2023/08.25.AT_Uploads/R999001283_2020-09_media-1.pdf
- item/profiles.csv: item, the product pages of the profiles of the lines 5, 6, 8, 10 and 12 with their plain cross-section
  (no closed grooves), "Technical Data". The pages are listed in https://www.item24.com/sitemaps/sitemap-il-*.xml.

Neither is part of this repository. Get them, then:

    pdftotext -table -enc UTF-8 R999001283_2020-09_media-1.pdf rexroth.txt      (xpdf 4.x)
    python tools/extract_profiles.py rexroth.txt out <folder with item's pages as <name>.html>

The size along x and y: the profile's two sides, the longer one along y where I_x is the larger. A row with the wrong number
of values, or an item page without its area, second moments or mass, stops the script.
"""
import csv
import html
import re
import sys
from decimal import Decimal
from pathlib import Path

COLUMNS = ["profile", "article", "width_m", "height_m", "area_m2", "i_x_m4", "i_y_m4", "i_t_m4", "w_x_m3", "w_y_m3", "w_t_m3",
           "mass_kg_m"]
NUMBER = r"([\d,]+(?:\.\d+)?)"  # thousands are set apart by a comma


def si(text, power):
    return format((Decimal(text) * Decimal(10) ** power).normalize(), "f") if text else ""


def row(profile, article, sides, a, ix, iy, it, wx, wy, wt, m):
    sides = sorted(sides, key=Decimal, reverse=Decimal(iy) > Decimal(ix))
    return [profile, article, si(sides[0], -3), si(sides[1], -3), si(a, -4), si(ix, -8), si(iy, -8), si(it, -8), si(wx, -6),
            si(wy, -6), si(wt, -6), m]


def rexroth(text):
    start = text.index("Moment    of  inertia")
    end = text.index("Rectangular", start)
    rows = []
    for line in text[start:end].splitlines():
        m = re.match(r"^\s*(\d+(?:\.\d+)?x\d+\S*(?: \S+)?(?: \S+)?)\s{2,}(\S.*)$", line)
        if not m:
            continue
        name = re.sub(r"\s+", " ", re.sub(r"\s{2,}\S+$", "", m[1]))
        # The name may be split from its variant by more than one blank ("45x45L   1N").
        rest = m[2].split()
        while rest and not re.fullmatch(r"\d+(\.\d+)?(/\d+)?", rest[0]):
            name += " " + rest.pop(0)
        if not re.fullmatch(r"(\d+(\.\d+)?/)?\d+(\.\d+)?", rest[0]) or len(rest) < 10:
            raise ValueError(f"row {line.strip()!r}")
        values = ["" if v == "–" else v for v in rest[1:9]]  # no torsion index printed for flat profiles
        if not all(re.fullmatch(r"\d+(\.\d+)?", v) for v in values if v) or "" in values[:5] + values[7:] or not re.fullmatch(r"\d+-\d+", rest[9]):
            raise ValueError(f"row {line.strip()!r}")
        sides = re.match(r"([\d.]+)x([\d.]+)(?:x([\d.]+))?", name)
        if sides[3]:  # an L: its overall sides
            sides = (sides[2], sides[3])
        elif "°" in name:  # a wedge: named by its angle
            continue
        else:
            sides = (sides[1], sides[2])
        a, ix, iy, wx, wy, it, wt, m_kg = values
        rows.append(row(name, "", sides, a, ix, iy, it, wx, wy, wt, m_kg))
    return rows


def item(page):
    text = page.read_text(encoding="utf-8", errors="replace")
    text = re.sub(r"<script.*?</script>|<style.*?</style>", "", text, flags=re.S)
    text = re.sub(r"\s+", " ", html.unescape(re.sub(r"<[^>]+>", " ", text)))
    name = re.search(r"Selected variant (?:Show all )?Profile (.+?), natural ([\d.]+)", text)
    if not name:
        raise ValueError(f"{page.name}: no name")

    def value(label, needed=True):
        m = re.search(re.escape(label) + r" ?= ?" + NUMBER, text)
        if not m and needed:
            raise ValueError(f"{page.name}: no {label}")
        return m[1].replace(",", "") if m else ""

    sides = re.search(r"\d+ (\d+(?:\.\d+)?)x(\d+(?:\.\d+)?)", name[1])
    return row(name[1], name[2], (sides[1], sides[2]), value("Cross-sectional area A"), value("x-axis I x"),
               value("y-axis I y"), value("torsional I t", False), value("x-axis W x", False), value("y-axis W y", False), "", value("Weight m"))


def write(path, rows):
    names = [r[0] for r in rows]
    if len(set(names)) != len(names):
        raise ValueError(f"{path.name}: {sorted({n for n in names if names.count(n) > 1})} twice")
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(COLUMNS)
        w.writerows(rows)
    print(f"{path}: {len(rows)} rows")


if __name__ == "__main__":
    if len(sys.argv) != 4:
        sys.exit("usage: extract_profiles.py <pdftotext output of Rexroth's catalogue> <output folder> <folder of item's pages>")
    out = Path(sys.argv[2])
    write(out / "strut_profiles.csv", rexroth(Path(sys.argv[1]).read_text(encoding="utf-8")))
    pages = sorted(Path(sys.argv[3]).glob("*.html"))
    write(out / "profiles.csv", [item(p) for p in pages])
