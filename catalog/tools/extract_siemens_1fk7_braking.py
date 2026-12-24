"""Extracts the armature short-circuit braking tables of the 1FK7 (Tables 6-15 to 6-17) and, beside each motor, the winding
data of its data sheet (Tables 7-...) from the Siemens configuration manual "Synchronous Motors 1FK7" (PFK7S, 12.2006,
6SN1197-0AD16-0BP1) into catalog/siemens/dynamic_braking_1fk7.csv. The one manual with both: it proves the derivation of a
winding from such a table (cataloglib/winding.py).

    pdftotext -table -enc UTF-8 manual.pdf manual.txt      (xpdf 4.x)
    python tools/extract_siemens_1fk7_braking.py manual.txt siemens
"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cataloglib.extraction import lines, number, write  # noqa: E402
from cataloglib.units import to_si  # noqa: E402
from cataloglib.winding import COLUMNS  # noqa: E402

SHEET = {"Rated speed": "speed", "No. of poles": "poles", "Winding resistance at 20°C": "resistance", "Cyclic inductance": "inductance"}


def main(text_file, out_dir):
    motor, versions, sheets, braking = None, [], {}, []
    for line in lines(text_file):
        text = line.strip()
        if m := re.search(r"Table 7-\d+\s+(1FK7\d{3})", text):
            motor, versions = m[1], []
        elif motor and text.startswith("Technical data"):
            versions = [f"{motor}-{v}" for v in re.findall(r"[–-](\d[A-Z]{2}\d{2})", text)]
        elif label := next((k for k in SHEET if text.startswith(k)), None):
            values = re.findall(r"(?<!\S)\d+(?:[.,]\d+)?(?!\S)", text[len(label):])
            for version, value in zip(versions, values[-len(versions):] if versions else []):
                sheets.setdefault(version, {})[SHEET[label]] = number(value)
        elif m := re.match(r"(1FK7\d{3}-\d[A-Z]{2}\d{2})((?:\s+[\d.]+){6})$", text):
            braking.append((m[1], m[2].split()))
    rows = []
    for part, values in braking:
        s = sheets[part]
        rows.append({"part_number": part, **dict(zip(COLUMNS, values)), "rated_speed_rad_s": to_si(s["speed"], "rpm"),
                     "pole_pairs": str(int(s["poles"]) // 2), "phase_resistance_20c_ohm": s["resistance"],
                     "phase_inductance_h": to_si(s["inductance"], "milli")})
    write(Path(out_dir) / "dynamic_braking_1fk7.csv", rows)


if __name__ == "__main__":
    main(*sys.argv[1:3])
