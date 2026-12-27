"""Extracts SICK's deTec4 light curtain (operating instructions 8021645/1YMU) and microScan3 Core I/O scanner (8016346/1YYU)
into catalog/sick/safety_devices.csv.

    pdftotext -table -enc UTF-8 operating_instructions_detec4....pdf detec4.txt      (xpdf 4.x; the scanner alike)
    python tools/catalog.py extract sick_safety detec4.txt microscan3.txt

A curtain is a sender with its receiver, a row per height and resolution, with the response time of the factory settings (uncoded
beams, no blanking, 2 samples, reduced resolution up to 2 beams). A scanner has the shortest response time its data sheet gives.
"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cataloglib.extraction import after, lines, write  # noqa: E402
from cataloglib.units import to_si  # noqa: E402


def find(text, pattern, start=0):
    """The first group of the first line from `start` that holds `pattern`."""
    return next(m[1] for m in (re.search(pattern, line) for line in text[start:]) if m)


def power(text, start):
    """"1.53 × 10–8" from a line on, as a plain decimal."""
    m = next(m for m in (re.search(r"([\d.]+) *[x×] *10[–-] *(\d+)", line) for line in text[start:start + 4]) if m)
    return f"{m[1]}e-{m[2]}"


def curtains(text):
    start = after(text, r"^Typ \(IEC 61496\)")
    common = {"kind": "light curtain", "esp_type": find(text, r"Type (\d)$", start), "category": find(text, r"Category (\d)$", start),
              "performance_level": find(text, r"PL ([a-e])$", start), "sil": find(text, r"SIL ?(\d)$", start - 6),
              "pfh_per_h": power(text, after(text, r"^PFHD", start)),
              "mission_time_s": years(find(text, r"(\d+) years", start))}
    # {(resolution, height): ms}: the first value under each resolution of the tables 93 to 105.
    response, height, resolution = {}, None, None
    for line in text[after(text, r"^Table 93: +Response time +of a single device in ms"):]:
        m = re.match(r"Table \d+: +Response time +of a single device .*height(?: +of)? +([\d,]+) +mm", line)
        if m:
            height = m[1].replace(",", "")
        elif re.match(r"(14|30) mm +Uncoded +Inactive +2x +≤ 2 +\d+$", line) and height:
            response[line[:2], height] = line.split()[-1]
        elif line.startswith("Table 106"):
            break
    weight = {}
    for line in text[after(text, r"^Table 114: Weight of sender"):]:
        if re.fullmatch(r"\d+ +\d+ +\d+", line):
            weight[line.split()[0]] = sum(map(int, line.split()[1:]))
        if line.startswith("1) Tolerance") or line.startswith("1)  Tolerance"):
            break
    rows = []
    for resolution, table in (("14", "116"), ("30", "117")):
        for line in text[after(text, rf"^Table {table}: Ordering information") + 1:]:
            m = re.fullmatch(r"(\d+) +\d{7} +(C4P-S\w+) +\d{7} +(C4P-E\w+)", line)
            if m:
                rows.append({"part_number": f"{m[2]}+{m[3]}", "vendor": "sick", "series": "deTec4", **common,
                             "resolution_min_m": to_si(resolution, "milli"), "resolution_max_m": to_si(resolution, "milli"),
                             "protective_height_m": to_si(m[1], "milli"), "response_time_s": to_si(response[resolution, m[1]], "milli"),
                             "mass_kg": to_si(str(weight[m[1]]), "milli")})
            elif rows and line.startswith(("Table 117", "Sender with")):
                break
    if len(rows) != 26 or len(response) != 26 or len(weight) != 13:
        raise ValueError(f"{len(rows)} curtains, {len(response)} response times, {len(weight)} weights")
    return rows


def years(text):
    return str(int(text) * 365 * 24 * 3600)


def scanners(text):
    safety = after(text, r"^Table 34: Safety-related")
    common = {"kind": "laser scanner", "esp_type": find(text, r"Type (\d)$", safety), "category": find(text, r"Category (\d)$", safety),
              "performance_level": find(text, r"PL ([a-e])$", safety), "sil": find(text, r"SIL (\d)$", safety),
              "pfh_per_h": power(text, after(text, r"^PFH ", safety)), "mission_time_s": years(find(text, r"(\d+) years", safety))}
    features = after(text, r"^Table 33: Features")
    sizes = re.findall(r"(\d+) mm", text[after(text, r"^Protective field resolution", features)])
    mass = find(text, r"^Weight .* ([\d.]+) kg", after(text, r"^Table 37: Mechanical"))
    quick, extra = after(text, r"^Response time", features), after(text, r"^Distance supplement for general", features)
    rows = []
    for line in text[after(text, r"^Table 47: Ordering information"):]:
        m = re.search(r"Core +I/O +I/O +≤ ([\d.]+) m +(MICS3-\w+) +\d{7}$", line)
        if m:
            nth = len(rows)
            rows.append({"part_number": m[2], "vendor": "sick", "series": "microScan3 Core I/O", **common,
                         "resolution_min_m": to_si(sizes[0], "milli"), "resolution_max_m": to_si(sizes[-1], "milli"),
                         "range_m": m[1], "response_time_s": to_si(find(text[quick:quick + 7][nth * 2:], r"≥ (\d+) ms"), "milli"),
                         "distance_supplement_m": to_si(find(text[extra:extra + 7][nth * 2:], r"(\d+) mm$"), "milli"), "mass_kg": mass})
        if line.startswith("Table 48"):
            break
    if len(rows) != 3:
        raise ValueError(f"{len(rows)} scanners")
    return rows


def main(detec4, out_dir, microscan3):
    def read(path):
        return [line.strip() for line in lines(path)]

    # One order of columns for both kinds: the scanner's extra ones are empty for a curtain.
    order = ["part_number", "vendor", "series", "kind", "esp_type", "category", "performance_level", "sil", "pfh_per_h", "mission_time_s",
             "resolution_min_m", "resolution_max_m", "protective_height_m", "range_m", "response_time_s", "distance_supplement_m", "mass_kg"]
    rows = curtains(read(detec4)) + scanners(read(microscan3))
    write(Path(out_dir) / "safety_devices.csv", [{c: row.get(c, "") for c in order} for row in rows])


if __name__ == "__main__":
    main(*sys.argv[1:4])
