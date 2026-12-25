"""Writes catalog/siemens/winding_derived.csv: resistance, inductance and voltage constant of the 1FK2 and 1FT2 windings, which Siemens prints
nowhere, worked out of the armature short-circuit braking table (cataloglib/winding.py has the method and its proof). The
manuals of the 1FK2 and the 1FT2 print the same table (1FT2 configuration manual 02/2022, Table 5-2: compared row by row).

    python tools/derive_siemens_winding.py siemens
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cataloglib.extraction import write  # noqa: E402
from cataloglib.table import ROOT, read_rows  # noqa: E402
from cataloglib.winding import derive  # noqa: E402


def rows(tables):
    speeds = {r["part_number"]: float(r["rated_speed_rad_s"]) for r in tables["siemens/motors_1fk2_s120.csv"]}
    out = []
    for series in ("1FK2", "1FT2"):
        for row in tables["siemens/dynamic_braking_1fk2.csv"]:
            r, low, high, inductance, emf, speed = derive(row, speeds[row["part_number"]])
            out.append({"part_number": row["part_number"].replace("1FK2", series), "phase_resistance_20c_ohm": f"{r:.4g}",
                        "phase_resistance_low_ohm": f"{low:.4g}", "phase_resistance_high_ohm": f"{high:.4g}",
                        "phase_inductance_times_pole_pairs_h": f"{inductance:.4g}",
                        "voltage_constant_v_s_rad": f"{emf:.4g}", "calculated_for_speed_rad_s": f"{speed:.5g}"})
    return out


if __name__ == "__main__":
    needed = ("siemens/motors_1fk2_s120.csv", "siemens/dynamic_braking_1fk2.csv")
    write(Path(sys.argv[1]) / "winding_derived.csv", rows({t: read_rows(ROOT / t) for t in needed}))
