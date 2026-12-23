"""Extracts the pinions PK1 and the racks of the Neugart rack system (catalogue chapter "Rack and pinion", 05.2026) into
catalog/neugart/pinions_pk1.csv and catalog/neugart/racks.csv.

    pdftotext -table -enc UTF-8 Neugart-Rack-System_2026_05_EN.pdf rack.txt      (xpdf 4.x)
    python tools/catalog.py extract neugart_rack rack.txt

Pages 160 and 161 (racks), 162 (pinions: technical data) and 163 (pinions: dimensions). The rows of 162 and 163 stand in
the same order; module and teeth of each pair must agree. The gearbox frame a pinion is for is read from its output shaft
length L56 and L57 on page 163, the same for all pinions of a frame. Neugart gives a pinion no order number here:
part_number is put together from type, module, teeth, helical (H) or straight (S), and frame.
"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cataloglib.extraction import after, lines, number, write  # noqa: E402
from cataloglib.units import to_si  # noqa: E402

# (L56, L57) in mm of a pinion on its gearbox: frame.
FRAMES = {("51", "39.1"): "070", ("52", "40.1"): "070", ("52", "42.9"): "090", ("53", "42.9"): "090", ("64", "54"): "115",
          ("69.5", "59.5"): "115", ("81", "65.9"): "142", ("81", "59.5"): "142", ("84", "68.9"): "142", ("84", "−"): "190"}


def pk1(part, count):
    """The values behind "PK1" of every pinion line."""
    rows = [re.search(r"\bPK1\s+([\d.].*)$", line) for line in part]
    rows = [m.group(1).split() for m in rows if m]
    if len(rows) != 28 or any(len(r) < count for r in rows):
        raise ValueError(f"{len(rows)} pinions: {rows}")
    return [r[:count] for r in rows]


def pinions(text):
    data = after(text, r"PK1 Pinion\s+Technical data")
    size = after(text, r"PK1 Pinion\s+Dimensions", data)
    end = after(text, r"PM1 Pinion\s+Technical data", size)
    helical = sum("PK1 " in line for line in text[data + 1:after(text, r"Pinion with straight teeth", data)])
    rows = []
    for i, (t, d) in enumerate(zip(pk1(text[data + 1:size], 8), pk1(text[size + 1:end], 8))):
        module, teeth, pitch, shift, feed, mass, torque, force = t
        if d[:2] != [module, teeth]:
            raise ValueError(f"pinion {t} on page 162 is {d} on page 163")
        frame, kind = FRAMES[(d[6], d[7])], "H" if i < helical else "S"
        # "094" for the module 3 pinion with 22 teeth: a lost decimal point, no weight.
        mass = "" if re.fullmatch(r"0\d+", mass) else number(mass)
        rows.append({"part_number": f"PK1-{module}-{teeth}{kind}-{frame}", "vendor": "neugart", "series": "PK1", "module_m": to_si(module, "milli"),
                     "teeth": teeth, "helix_angle_rad": to_si("19.5283", "degree") if kind == "H" else "0", "gearbox_frame": frame,
                     "pitch_diameter_m": to_si(number(pitch), "milli"), "profile_shift_factor": number(shift),
                     "feed_per_rev_m": to_si(number(feed), "milli"), "max_torque_nm": torque, "max_feed_force_n": force,
                     "tip_diameter_m": to_si(number(d[2]), "milli"), "width_m": to_si(d[4], "milli"), "quality": "6", "mass_kg": mass})
    return rows


def racks(text):
    rows, straight = [], after(text, r"^\s*Straight rack")
    pitch = {}
    for i, line in enumerate(text):
        m = re.match(r"^\s*(NRS(\d\d)-6B\d+-(R1|L0))\s+(.*)$", line)
        if not m:
            continue
        name, values = m.group(1), m.group(4).split()
        if len(values) > 12:                       # dimensions: ..., h0, z, number of mounting holes
            pitch[name] = (values[-3], values[-2], values[7 if i < straight else 6])
        else:                                      # article number, module, length, weight
            article, module, length, mass = values[:4]
            h0, z, width = pitch[name]
            rows.append({"part_number": name, "vendor": "neugart", "series": "NRS", "order_number": article, "module_m": to_si(module, "milli"),
                         "helix_angle_rad": to_si("19.5283", "degree") if name.endswith("R1") else "0", "length_m": to_si(number(length), "milli"),
                         "teeth": z, "width_m": to_si(number(width), "milli"), "pitch_line_height_m": to_si(number(h0), "milli"),
                         "quality": "6", "mass_kg": number(mass)})
    if len(rows) != 16:
        raise ValueError(f"{len(rows)} racks, expected 16")
    return rows


def main(text_file, out_dir):
    text = lines(text_file)
    write(Path(out_dir) / "pinions_pk1.csv", pinions(text))
    write(Path(out_dir) / "racks.csv", racks(text))


if __name__ == "__main__":
    main(*sys.argv[1:3])
