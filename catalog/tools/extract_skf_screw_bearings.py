"""Extracts SKF's double direction angular contact thrust ball bearings for screw drives (series BEAS and BEAM; brochure
BU/P2 06570/2 EN, April 2012) into catalog/skf/screw_bearings.csv: load ratings, speed and weight from the product tables,
axial stiffness from table 3, preload and frictional moment from table 8.

    pdftotext -table -enc UTF-8 06570_2-EN.pdf skf.txt      (xpdf 4.x)
    python tools/catalog.py extract skf_screw_bearings skf.txt
"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cataloglib.extraction import cells, lines, number, write  # noqa: E402
from cataloglib.units import to_si  # noqa: E402


def whole(text):
    return text.replace(" ", "").replace("\u00a0", "")


def main(text_file, out_dir):
    stiffness, preload, rows, bore = {}, {}, [], None
    for line in lines(text_file):
        tail = re.search(r"\b(BEA[SM]) (\d{6}) +BEA[SM] [\d/]+ {2,}(.*)$", line)
        if tail:
            name, values = f"{tail.group(1)} {tail.group(2)}", [whole(v) for v in re.split(r" {2,}", tail.group(3).strip())]
            if len(values) == 2 and name not in stiffness:
                stiffness[name] = values[0]                        # N/um; the pivotal stiffness is not kept
            elif len(values) >= 3 and values[1] in "–-":
                preload[name] = (values[0], number(values[2]))
            continue
        product = re.search(r"\b(BEA[SM]) +(\d{6})(-\S+) +BEA[SM]", line)
        if not product:
            continue
        head = cells(re.sub(r"(\d) {1,2}(\d{3})\b", r"\1\2", line[:product.start()]))     # "5  300" r/min
        if len(head) == 8:
            bore, head = head[0], head[1:]
        if len(head) != 7:
            raise ValueError(line)
        outer, width, c, c0, limit, speed, mass = head
        name = f"{product.group(1)} {product.group(2)}"
        sealed = product.group(3).startswith("-2RS")
        moment = preload[name][1]
        rows.append({"part_number": name + product.group(3), "vendor": "skf", "kind": "double direction angular contact thrust ball bearing",
                     "bore_m": to_si(bore, "milli"), "outside_diameter_m": to_si(outer, "milli"), "width_m": to_si(width, "milli"),
                     "dynamic_load_rating_n": to_si(number(c), "kilo"), "static_load_rating_n": to_si(number(c0), "kilo"),
                     "fatigue_load_limit_n": to_si(number(limit), "kilo"), "limiting_speed_rad_s": to_si(speed, "rpm"),
                     "axial_stiffness_n_m": f"{int(stiffness[name])}000000", "preload_n": preload[name][0],
                     # The printed moment is that with seals; with shields it is half (footnote of table 8).
                     "friction_torque_nm": moment if sealed else f"{float(moment) / 2:g}", "mass_kg": number(mass)})
    if len(rows) != 46 or len(stiffness) != 19:
        raise ValueError(f"{len(rows)} bearings of {len(stiffness)} sizes")
    write(Path(out_dir) / "screw_bearings.csv", rows)


if __name__ == "__main__":
    main(*sys.argv[1:3])
