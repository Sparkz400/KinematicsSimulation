"""Tests of the catalogue's tools: python -m unittest discover -s tools/tests (from the catalogue's folder)."""

import math
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from cataloglib import checks, checks_parts, legacy  # noqa: E402,F401 (checks first: it loads checks_parts)
from cataloglib.table import ROOT, read_rows  # noqa: E402
from cataloglib.units import CONVERSIONS  # noqa: E402
from cataloglib.validate import validate  # noqa: E402


def errors(root, run_checks=True):
    found = []
    validate(root, run_checks, report=found.append)
    return found


class Catalogue(unittest.TestCase):
    def test_the_catalogue_is_valid(self):
        self.assertEqual(errors(ROOT), [])

    def test_a_broken_copy_fails_for_the_reason_it_is_broken(self):
        def broken(edit, expected):
            with tempfile.TemporaryDirectory() as scratch:
                root = Path(scratch) / "catalog"
                shutil.copytree(ROOT, root, ignore=shutil.ignore_patterns("__pycache__"))
                edit(root)
                found = errors(root, run_checks=False)
                self.assertTrue(any(expected in e for e in found), f"expected '{expected}' in {found}")

        def replace(file, old, new):
            def edit(root):
                text = (root / file).read_text(encoding="utf-8")
                self.assertIn(old, text)
                (root / file).write_text(text.replace(old, new, 1), encoding="utf-8")
            return edit

        broken(replace("siemens/gearbox_nrk.meta.toml", 'default_source = "gearboxes"\n', ""), "no source")
        broken(replace("siemens/gearbox_nrk.csv", ",0.98,", ",ninety-eight,"), "is not of type 'number'")
        broken(replace("siemens/gearbox_nrk.csv", ",0.98,", ",nan,"), "is not of type 'number'")
        broken(replace("siemens/gearbox_nrk.csv", ",0.98,", ",inf,"), "is not of type 'number'")
        broken(replace("siemens/gearbox_nrk.csv", ",0.98,", ",-0.98,"), "less than the minimum")
        broken(replace("siemens/converters_s210.csv", "part_number,", "article,"), "Additional properties")
        broken(replace("siemens/converters_s210.csv", "6SL3210-5HB10-8UF0", "6SL3210-5HB10-1UF0"), "is also on line")
        broken(replace("siemens/braking_s210.meta.toml", 'fields = ["dc_link_overvoltage_v"]', 'fields = ["trip_v"]'), "provenance: no column trip_v")
        broken(replace("siemens/dc_link_measured.meta.toml", 'method = "measured: worked out from the trace as the notes describe"', 'method = "[estimate]"'), "does not match")
        broken(replace("siemens/motors_s210.meta.toml", 'date = "2024-01"', 'date = "January 2024"'), "does not match")
        broken(replace("bahr/belt_axes.csv", "de_21_30_100_ELZI\n", "de_21_30_100_ELZX\n"), "unknown source de_21_30_100_ELZX")
        broken(lambda root: shutil.copy(root / "megadyne/belts.csv", root / "megadyne/belts_copy.csv"), "not listed in catalog.toml")
        broken(replace("catalog.toml", "schema_version = 1", "schema_version = 2"), "schema_version 2")

    def test_every_table_converts_back_to_what_its_extraction_writes(self):
        # A row of the catalogue, turned back into the units of its document, comes out of `convert_rows` as it is:
        # the column maps the extractions go through hold for the data that is there.
        for name, (table, _, _, columns) in legacy.TABLES.items():
            rows = read_rows(ROOT / table)
            back = []
            for row in rows:
                old = {}
                for before, after, conversion in columns:
                    if after is None:
                        old[before] = "x"
                    elif conversion == "same" or row[after] == "":
                        old[before] = row[after]
                    else:
                        old[before] = repr(float(row[after]) / float(CONVERSIONS[conversion][0]))
                back.append(old)
            header, again = legacy.convert_rows(back, columns, name)
            for row, new in zip(rows, again):
                for column in header:
                    a, b = row[column], new[column]
                    same = a == b or (a and b and math.isclose(float(a), float(b), rel_tol=1e-12))
                    self.assertTrue(same, f"{table} {column}: {a} became {b}")

    def test_another_makers_motor_that_does_not_fit_its_own_numbers_fails_the_checks(self):
        from cataloglib import checks
        # A made-up motor that fits: Kt = 2 N m / 1.6 A = 1.25, Ke = 1.25 / sqrt(3) = 0.7217 V s/rad line to line,
        # rated 1.8 N m x 314.16 rad/s = 565 W, L / R = 0.02 H / 5 ohm = 4 ms.
        motor = {"part_number": "X1", "vendor": "maker", "series": "X", "line_voltage_v": "400", "static_torque_nm": "2",
                 "stall_current_a": "1.6", "rated_torque_nm": "1.8", "rated_current_a": "1.5", "rated_speed_rad_s": "314.16",
                 "rated_power_w": "565", "max_torque_nm": "8", "max_current_a": "7", "max_speed_rad_s": "600",
                 "torque_constant_nm_a": "1.25", "voltage_constant_v_s_rad": "0.7217", "line_resistance_20c_ohm": "5",
                 "line_inductance_h": "0.02", "pole_pairs": "4", "rotor_inertia_kgm2": "1e-4",
                 "rotor_inertia_with_brake_kgm2": "1.2e-4", "mass_kg": "2", "mass_with_brake_kg": "2.4",
                 "thermal_time_constant_s": "1200", "paired_drive": "D1", "source": ""}
        drive = {"part_number": "D1", "vendor": "maker", "series": "D", "supply": "3 AC 400 V", "line_voltage_v": "400",
                 "axes": "1", "rated_output_current_a": "2", "max_output_current_a": "6", "max_current_duration_s": "2",
                 "dc_link_voltage_v": "565", "dc_link_capacitance_f": "", "braking_resistor_internal_ohm": "",
                 "braking_resistor_continuous_w": "", "braking_resistor_peak_w": "", "min_braking_resistance_ohm": "",
                 "braking_threshold_v": "780", "dc_link_overvoltage_v": "850", "source": ""}

        def found(**changes):
            tables = {"maker/motors_x.csv": [dict(motor, **changes)], "maker/drives_d.csv": [drive]}
            return checks.vendor_motors_are_plausible_and_their_drives_exist(tables) + checks.vendor_drives_are_plausible(tables)

        self.assertEqual(found(), [])
        # Ke printed per phase or as a peak: sqrt(3) x 0.7217 x sqrt(2) = 1.77, 41 % off Kt.
        self.assertTrue(any("voltage_constant" in e for e in found(voltage_constant_v_s_rad="1.0206")))
        self.assertTrue(any("rated_power_w" in e for e in found(rated_power_w="5650")))
        self.assertTrue(any("not in a maker drive table" in e for e in found(paired_drive="D2")))
        self.assertTrue(any("needs 3.5 A" in e for e in found(rated_current_a="3.5", stall_current_a="", torque_constant_nm_a="")))
        self.assertTrue(any("L / R" in e for e in found(line_inductance_h="2")))

    def test_a_winding_the_braking_table_does_not_give_is_named(self):
        names = ["siemens/dynamic_braking_1fk7.csv", "siemens/dynamic_braking_1fk2.csv", "siemens/winding_derived.csv",
                 "siemens/motors_1fk2_s120.csv", "siemens/motors_1ft2_s120.csv"]
        tables = {t: read_rows(ROOT / t) for t in names}
        check = checks.the_braking_table_gives_the_printed_resistances
        self.assertEqual(check(tables), [])
        # The 2.0 ohm (0.667 a phase) the simulator took for the 1FK2105-4AF until 24 December 2026.
        rows = [dict(r) for r in tables["siemens/winding_derived.csv"]]
        next(r for r in rows if r["part_number"] == "1FK2105-4AF")["phase_resistance_20c_ohm"] = "0.667"
        self.assertTrue(any("1FK2105-4AF: phase_resistance" in e for e in check({**tables, "siemens/winding_derived.csv": rows})))
        # A printed resistance between two terminals, twice a phase's, is no phase's.
        printed = [dict(r) for r in tables["siemens/dynamic_braking_1fk7.csv"]]
        printed[0]["phase_resistance_20c_ohm"] = str(2 * float(printed[0]["phase_resistance_20c_ohm"]))
        self.assertTrue(any(printed[0]["part_number"] in e for e in check({**tables, "siemens/dynamic_braking_1fk7.csv": printed})))

    def test_bad_data_is_reported_not_a_traceback(self):
        # run_checks=True: a table that names no table of its class schema, and a CSV row with fewer fields than the
        # header (csv.DictReader fills the missing ones with None) are errors in the list, not exceptions.
        def copy(edit):
            scratch = tempfile.TemporaryDirectory()
            self.addCleanup(scratch.cleanup)
            root = Path(scratch.name) / "catalog"
            shutil.copytree(ROOT, root, ignore=shutil.ignore_patterns("__pycache__"))
            edit(root)
            return errors(root)

        def table(root):
            f = root / "gates/belt_tooth_load.meta.toml"
            f.write_text(f.read_text(encoding="utf-8").replace('table = "tooth_load"', 'table = "nonexistent"'), encoding="utf-8")

        self.assertTrue(any("has no table nonexistent" in e for e in copy(table)))

        def short(root):
            f = root / "festo/belt_axes.csv"
            lines = f.read_text(encoding="utf-8").splitlines()
            lines[1] = ",".join(lines[1].split(",")[:6])
            f.write_text("\n".join(lines) + "\n", encoding="utf-8")

        self.assertTrue(any("fields, the header has" in e for e in copy(short)))

    def test_the_checks_of_the_part_kinds_find_a_wrong_value(self):
        # Each check of checks_parts.py passes on the tables as they are and names the value broken here.
        tables = {t: read_rows(ROOT / t) for t in [*legacy.TABLES, "siemens/power_supplies_24v.csv", *(f"{t}.csv" for t in (
            "heidenhain/linear_encoders", "renishaw/linear_encoders", "igus/cable_chains", "ace/shock_absorbers", "skf/screw_bearings", "certex/wire_ropes"))] if (ROOT / t).is_file()}

        def broken(check, table, part, column, value, expected, **where):
            self.assertEqual(check(tables), [])
            rows = [dict(r) for r in tables[table]]
            row = next(r for r in rows if r["part_number"] == part and all(r[k] == v for k, v in where.items()))
            self.assertNotEqual(row[column], value)
            row[column] = value
            found = check({**tables, table: rows})
            self.assertTrue(any(part in e and expected in e for e in found), f"expected '{expected}' in {found}")

        c = checks_parts
        steppers, curves = "festo/stepper_motors.csv", "festo/stepper_torque_curves.csv"
        # The 42-L holds 0.162 x 3.7 = 0.60 N m; 6.3 is its 0.63 with a slipped point.
        broken(c.stepper_motors_agree_with_their_own_physics, steppers, "EMMT-ST-42-L", "holding_torque_nm", "6.3", "holding torque")
        broken(c.stepper_motors_agree_with_their_own_physics, steppers, "EMMT-ST-42-L", "phase_voltage_constant_v_s_rad", "0.0716", "sqrt(2) Ke")
        broken(c.stepper_motors_agree_with_their_own_physics, steppers, "EMMT-ST-42-L", "phase_inductance_h", "0.00145", "is not Lq")
        broken(c.stepper_motors_agree_with_their_own_physics, curves, "EMMT-ST-42-L", "torque_nm", "0.54", "starts at", speed_rad_s="0.0",
               quantity="peak_torque_48v")
        # At 215.4 rad/s 0.3 N m without field weakening, 0.38 with it.
        broken(c.stepper_motors_agree_with_their_own_physics, curves, "EMMT-ST-42-L", "torque_nm", "0.2", "with field weakening",
               speed_rad_s="206.19319783061007")
        motors = "siemens/induction_motors_1le1003.csv"
        # 1.1 kW at 2885 r/min is 3.64 N m; sqrt(3) x 400 V x 2.25 A x 0.85 x 0.827 = 1096 W.
        broken(c.induction_motors_agree_with_their_own_physics, motors, "1LE1003-0DA3", "rated_torque_nm", "4.9", "P / omega")
        broken(c.induction_motors_agree_with_their_own_physics, motors, "1LE1003-0DA3", "power_factor", "0.827", "sqrt(3) U I")
        broken(c.induction_motors_agree_with_their_own_physics, motors, "1LE1003-0EA4", "rotor_inertia_kgm2", "0.0013", "below that of the smaller")
        couplings = "mayr/couplings.csv"
        broken(c.mayr_couplings_agree_with_their_own_sums, couplings, "ROBA-ES-24-98ShA", "torsional_stiffness_nm_rad", "820", "below that of the smaller")
        broken(c.mayr_couplings_agree_with_their_own_sums, couplings, "ROBA-ES-24-98ShA", "max_torque_nm", "60", "not twice")
        broken(c.mayr_couplings_agree_with_their_own_sums, couplings, "ROBA-ES-24-98ShA", "element_inertia_kgm2", "0.0001", "two hubs and the element")
        broken(c.mayr_brakes_are_plausible, "mayr/holding_brakes.csv", "ROBA-stop-M-8-891.10", "holding_torque_nm", "8", "holds no more")
        # Module 2, 18 teeth, 19.5283 degrees: 2 x 18 / cos = 38.197 mm; straight it would be 36 mm.
        pinions, racks = "neugart/pinions_pk1.csv", "neugart/racks.csv"
        broken(c.neugart_pinions_and_racks_agree_with_their_geometry, pinions, "PK1-2-18H-070", "pitch_diameter_m", "0.036", "m z / cos(beta)")
        broken(c.neugart_pinions_and_racks_agree_with_their_geometry, pinions, "PK1-2-18H-070", "max_feed_force_n", "11080", "2 T / d")
        broken(c.neugart_pinions_and_racks_agree_with_their_geometry, racks, tables[racks][0]["part_number"], "teeth", "77", "z pi m / cos(beta)")
        # C 2.9 l/(s bar), b 0.35: 2.9 x 7 x sqrt(1 - ((6/7 - 0.35) / 0.65)^2) = 12.7 l/s = 762 l/min; printed 700.
        broken(c.festo_valves_agree_with_iso_6358, "festo/valves.csv", "VUVS-L20-M52-MD-G18-F7", "sonic_conductance_m3_s_pa", "0.000000053", "C and b give")
        broken(c.festo_valves_agree_with_iso_6358, "festo/valves.csv", "MPYE-5-1/4-010-B", "bandwidth_hz", "", "bandwidth_hz")
        # 0.7 bar on 25 mm: 34.4 N, printed 34 N; on the whole 30 mm 49.5 N.
        broken(c.festo_cups_and_ejectors_are_plausible, "festo/suction_cups.csv", "VAS-30-1/8-NBR", "holding_force_n", "56", "effective area")
        broken(c.festo_cups_and_ejectors_are_plausible, "festo/suction_cups.csv", "VAS-30-1/8-SI-B", "holding_force_n", "56", "whole cup")
        broken(c.festo_cups_and_ejectors_are_plausible, "festo/vacuum_generators.csv", "VN-07-H", "max_vacuum", "0.088", "vacuum 0.088")
        broken(c.schaeffler_bearings_are_plausible, "schaeffler/deep_groove_bearings.csv", "6206-C", "bore_m", "0.035", "does not fit its number")
        broken(c.schaeffler_bearings_are_plausible, "schaeffler/deep_groove_bearings.csv", "6206-C", "static_load_rating_n", "1130", "C0")
        broken(c.iwis_chains_are_plausible, "iwis/roller_chains.csv", "08B-2", "pitch_m", "0.015875", "by its name")
        broken(c.iwis_chains_are_plausible, "iwis/roller_chains.csv", "08B-2", "mass_kg_m", "0.69", "per strand")
        supplies = "siemens/power_supplies_24v.csv"
        broken(c.siemens_24v_supplies_are_plausible, supplies, "6EP1437-3BA10", "short_time_current_a", "60", "3 times")
        broken(c.siemens_24v_supplies_are_plausible, supplies, "6EP1437-3BA10", "overload_current_a", "4.4", "out of order")
        broken(c.linear_encoders_are_plausible, "heidenhain/linear_encoders.csv", "LIC-4113-3UM", "accuracy_m", "0.000005", "by its name")
        broken(c.linear_encoders_are_plausible, "renishaw/linear_encoders.csv", "RESOLUTE-RTLA30", "measuring_step_m", "0.000001", "out of order")
        chains, absorbers, bearings = "igus/cable_chains.csv", "ace/shock_absorbers.csv", "skf/screw_bearings.csv"
        broken(c.igus_chains_are_plausible, chains, "2400.02.250.0", "bend_radius_m", "0.2", "does not fit its number")
        broken(c.igus_chains_are_plausible, chains, "2400.02.250.0", "mass_kg_m", "7.7", "another bend radius")
        broken(c.ace_absorbers_are_plausible, absorbers, "MC3325EUM-1", "energy_per_stroke_j", "310", "same size")
        broken(c.ace_absorbers_are_plausible, absorbers, "MC3325EUM-1", "min_effective_mass_kg", "12", "leave a gap")
        # 26 000 N, C0 46 500 N; 650 N/um with 1650 N of preload.
        broken(c.skf_screw_bearings_are_plausible, bearings, "BEAS 020052-2RS", "static_load_rating_n", "4650", "C0 is")
        broken(c.skf_screw_bearings_are_plausible, bearings, "BEAS 020052-2RS", "axial_stiffness_n_m", "65000000", "fit the preload")
        # 0.307 x 6^2 x 1770 = 19.56 kN, printed 19.6.
        broken(c.certex_ropes_are_plausible, "certex/wire_ropes.csv", "S14-6-1770", "min_breaking_force_n", "21600", "K d^2 R")
        broken(c.certex_ropes_are_plausible, "certex/wire_ropes.csv", "S14-6-1770", "mass_kg_m", "0.18", "times the metal's")

    def test_a_column_without_a_map_is_refused(self):
        with self.assertRaises(SystemExit):
            legacy.convert_rows([{"article": "1FK2", "colour": "blue"}], [("article", "part_number", "same")], "test")


if __name__ == "__main__":
    unittest.main()
