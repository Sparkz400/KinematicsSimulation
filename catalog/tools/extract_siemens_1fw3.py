"""Extracts the Siemens complete torque motors 1FW3 (configuration manual 6SN1197-0AD70-0BP5, 07/2011, chapter 4.1) into
catalog/siemens/torque_motors_1fw3.csv.

    pdftotext -table -enc UTF-8 1FW3_en-US.pdf 1fw3.txt      (xpdf 4.x)
    python tools/catalog.py extract siemens_1fw3 1fw3.txt

One table per winding, with a block of mechanical data per shaft version; a row here is a winding with a shaft.
"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cataloglib.extraction import cells, lines, write  # noqa: E402
from cataloglib.units import to_si  # noqa: E402

COMMON = [("rated_speed_rad_s", "Rated speed", "rpm"), ("rated_torque_nm", "Rated torque", "same"),
          ("rated_power_w", "Rated power", "kilo"), ("rated_current_a", "Rated current", "same"),
          ("static_torque_nm", "Static torque", "same"), ("stall_current_a", "Stall current", "same"),
          ("max_speed_mechanical_rad_s", "Max. permissible speed (mech.)", "rpm"),
          ("max_speed_inverter_rad_s", "Max. permissible speed (converter)", "rpm"),
          ("max_torque_nm", "Maximum torque", "same"), ("max_current_a", "Maximum current", "same"),
          ("poles", "Number of poles", "same"), ("torque_constant_nm_a", "Torque constant", "same"),
          ("voltage_constant_v_s_rad", "Voltage constant", "v_per_krpm"),
          ("phase_resistance_20c_ohm", "Winding resistance", "same"), ("phase_inductance_h", "Rotating field inductance", "milli"),
          ("electrical_time_constant_s", "Electrical time constant", "milli"),
          ("thermal_time_constant_s", "Thermal time constant", "minute")]
SHAFT = [("mechanical_time_constant_s", "Mechanical time constant", "milli"), ("rotor_inertia_kgm2", "Moment of inertia", "same"),
         ("shaft_torsional_stiffness_nm_rad", "Shaft torsional stiffness", "same"), ("mass_kg", "Weight", "same")]
# Misprints of the chapter that the same manual gives right elsewhere: {(motor, shaft or ""): {column: (printed, right)}}.
MISPRINTS = {
    # Table 1-3: 300 N m, as the printed 15.7 kW at 500 r/min and M0 = 315 N m ask for.
    ("1FW3201-1.L", ""): {"rated_torque_nm": ("500", "300")},
    # The solid shaft's column repeats the hollow shaft's; table 4-33 (the same shaft) has the right pair.
    ("1FW3206-1.E", "solid"): {"rotor_inertia_kgm2": ("0.97", "0.84"), "shaft_torsional_stiffness_nm_rad": ("12400000", "2620000")},
    ("1FW3206-1.H", "solid"): {"shaft_torsional_stiffness_nm_rad": ("12400000", "2620000")},
}
SHAFTS = ["hollow", "solid", "plug-on"]     # the order of the blocks


def read(block, columns):
    out = {}
    for column, label, unit in columns:
        line = next(line for line in block if line.startswith(label))
        value = cells(line)[-1]
        out[column] = to_si(format(float(value), ".0f") if "E" in value.upper() else value, unit)
    return out


def main(document, out_dir):
    text = [line.lstrip("\f").strip() for line in lines(document)]
    starts = [i for i, line in enumerate(text) if line.startswith("Configuration data ") and "1FW3" in line]
    if len(starts) != 49:
        raise ValueError(f"{len(starts)} tables, expected 49")
    rows = []
    for start in starts:
        end = next(i for i in range(start, len(text)) if text[i].startswith("The specified rated data are valid for a 600 V"))
        block = text[start:end]
        motor, digit, speed = re.search(r"(1FW3\d{3})-(\d)\W+([A-Z])$", block[0]).groups()
        # The table of the 1FW3281 with 150 r/min prints "-1"; the manual's tables 1-3 and 1-4 have "-2", as for every
        # other motor of shaft height 280 with this speed.
        if (motor, digit, speed) == ("1FW3281", "1", "E"):
            digit = "2"
        common = read(block, COMMON)
        parts = [i for i, line in enumerate(block) if line.startswith("Mechanical data")]
        for shaft, a, b in zip(SHAFTS, parts, [*parts[1:], len(block)]):
            # The 1FW3150-1.P heads all three blocks "hollow": they are in the order of the others.
            if not re.search(shaft if motor + speed != "1FW3150P" else "Hollow", block[a], re.I):
                raise ValueError(f"{motor}: {block[a]} for {shaft}")
            name = f"{motor}-{digit}.{speed}"
            row = {"part_number": f"{name}-{shaft}", "vendor": "siemens", "series": "1FW3", "shaft": shaft,
                   "cooling": "water cooling", "shaft_height_m": {"15": "0.15", "20": "0.2", "28": "0.28"}[motor[4:6]],
                   "dc_link_voltage_v": "600", **common, **read(block[a:b], SHAFT)}
            for column, (printed, right) in {**MISPRINTS.get((name, ""), {}), **MISPRINTS.get((name, shaft), {})}.items():
                if row[column] != printed:
                    raise ValueError(f"{name} {shaft}: {column} is {row[column]}, not the known misprint")
                row[column] = right
            rows.append(row)
    write(Path(out_dir) / "torque_motors_1fw3.csv", rows)


if __name__ == "__main__":
    main(*sys.argv[1:3])
