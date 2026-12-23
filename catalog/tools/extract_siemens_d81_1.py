"""Extracts the SIMOTICS GP 1LE1003 induction motors (IE3, aluminium, self-ventilated, 2 to 8 poles) from the Siemens
catalogue D 81.1 (05/2018) into catalog/siemens/induction_motors_1le1003.csv.

    pdftotext -table -enc UTF-8 d81_1_2018.pdf d81_1.txt      (xpdf 4.x)
    python tools/catalog.py extract siemens_d81_1 d81_1.txt

Reads the "Selection and ordering data" of pages 2/13 to 2/15. A motor's line has 18 values and, on some, the efficiency
class at the 60 Hz power (IE1, IE2); a line with another number of values stops the script.
"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cataloglib.extraction import after, lines, number, write  # noqa: E402
from cataloglib.units import to_si  # noqa: E402

COUNT = {2: 14, 4: 14, 6: 14, 8: 7}


def main(text_file, out_dir):
    text = lines(text_file)
    start = after(text, r"2-pole: 3000 rpm at 50 Hz")
    end = after(text, r"Siemens D 81\.1 · 05/2018\s+2/15", start)
    poles, rows = None, []
    for line in text[start:end]:
        heading = re.search(r"(\d)-pole: \d+ rpm at 50 Hz", line)
        if heading:
            poles = int(heading.group(1))
        article = re.search(r"1LE1003-(\d[A-Z][A-Z]\d)■-■■■■", line)
        if not article:
            continue
        before, behind = line[:article.start()].split(), line[article.end():].split()
        values = [t for t in before if not re.fullmatch(r"IE\d", t)]
        if len(values) != 16 or len(behind) != 2 or not re.fullmatch("[SML]", values[3]):
            raise ValueError(f"{len(values)} + {len(behind)} values in {line.strip()!r}")
        p50, _p60, frame, length, n, t, e4, e3, e2, cos, i, tlr, ilr, tb, _lpf, _lw = values
        rows.append({
            "part_number": "1LE1003-" + article.group(1), "vendor": "siemens", "series": "SIMOTICS GP 1LE1003",
            "efficiency_class": "IE3", "frame": f"{frame} {length}", "pole_pairs": poles // 2,
            "line_voltage_v": "400", "rated_frequency_hz": "50",
            "rated_power_w": to_si(number(p50), "kilo"), "rated_speed_rad_s": to_si(number(n), "rpm"),
            "rated_torque_nm": number(t), "efficiency_full_load": to_si(number(e4), "percent"),
            "efficiency_three_quarter_load": to_si(number(e3), "percent"),
            "efficiency_half_load": to_si(number(e2), "percent"), "power_factor": number(cos),
            "rated_current_a": number(i), "starting_torque_ratio": number(tlr), "starting_current_ratio": number(ilr),
            "breakdown_torque_ratio": number(tb), "rotor_inertia_kgm2": number(behind[1]), "mass_kg": number(behind[0])})
    for p, count in COUNT.items():
        found = sum(r["pole_pairs"] == p // 2 for r in rows)
        if found != count:
            raise ValueError(f"{found} motors with {p} poles, expected {count}")
    write(Path(out_dir) / "induction_motors_1le1003.csv", rows)


if __name__ == "__main__":
    main(*sys.argv[1:3])
