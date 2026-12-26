"""Hand checks for the independent replay analysis. Run with python tools/test_validate_replay.py."""
import math
import tempfile
import tomllib
import unittest
from pathlib import Path

from validate_replay import evaluate, run, source_statistics, statistics_of


class ReplayTest(unittest.TestCase):
    def test_winding_bounds_use_the_same_three_phases_as_the_motor(self):
        # The model uses the three-phase equivalent. 3 x 0.12 ohm and
        # 3 x 3.1 mH at nominal. Apply the same conversion to both ends
        # of each estimated interval. Tolerance only for decimal rounding.
        path = Path(__file__).resolve().parents[1] / "datasets/isw-ball-screw-axis/machine.toml"
        with path.open("rb") as f:
            cfg = tomllib.load(f)
        for key, phase in [("resistance_ohm", (.10, .12, .15)),
                           ("d_inductance_h", (.0025, .0031, .0037))]:
            with self.subTest(key=key):
                lo, hi = cfg["bounds"]["motor"][key]
                for actual, single in zip((lo, cfg["motor"][key], hi), phase):
                    self.assertAlmostEqual(actual, 3 * single, delta=1e-14)

    def test_signed_errors_and_scale(self):
        result = statistics_of([(0, 1, 4), (1, 2, -2)])
        self.assertEqual(result["bias"], -0.5)
        self.assertEqual(result["rms"], math.sqrt(12.5))
        self.assertEqual(result["max_over_peak"], 2)
        self.assertEqual(result["signed_at_max"], -4)
        self.assertEqual(result["peak_time_s"], 1)
        self.assertIsNone(statistics_of([(0, 0, 1)])["rms_over_peak"])

    def test_invalid_rows(self):
        for rows in [[], [(0, 1, math.nan)], [(0, 1, 2), (0, 2, 3)], [(1, 0, 0), (0, 1, 2)]]:
            with self.subTest(rows=rows), self.assertRaises(ValueError):
                statistics_of(rows)

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def read(self, text, **case):
        path = self.root / "overlay.csv"
        path.write_text(text, encoding="utf-8")
        protocol = dict(max_period_error_s=1e-8, units={"torque": "N m"}, tail_samples=1)
        return evaluate(path, 0.001, protocol, dict(file=path.name, **case))

    header = "time,m.torque_measured,m.torque_simulated\n"

    def test_full_window_tail_and_identity(self):
        raw = self.header + "0,1,4\n0.001,2,-2\n0.002,3,3\n"
        result = self.read(raw, window_s=[0.0, 0.001])
        windows = result["channels"]["m.torque"]["windows"]
        self.assertEqual([windows[k]["n"] for k in ("full", "window", "tail")], [3, 2, 1])
        self.assertEqual(windows["tail"]["max_abs"], 0)
        shifted = self.header.replace("m.", "a.") + "1,1,0\n1.001,2,0\n1.002,3,0\n"
        self.assertEqual(result["measured_sha256"], self.read(shifted)["measured_sha256"])
        with self.assertRaises(ValueError):
            self.read(raw, window_s=[0, 0.003])

    def test_export_preserves_extrema_and_escapes_signal_names(self):
        import xml.etree.ElementTree as ET
        from replay_plot import figure, vertices
        values = [0] * 10000
        values[15:17] = [-4, 3]
        indices = list(vertices(values, 100))
        self.assertEqual(indices, sorted(set(indices)))
        self.assertTrue({0, 15, 16, 9999}.issubset(indices))
        rows = [(0.01 * i, 0, v) for i, v in enumerate(values)]
        for segment in (rows, rows[:1]):
            svg = figure("a&b", "<torque>", "N m", segment, statistics_of(segment), "de")
            root = ET.fromstring(svg)
            self.assertIn("<torque>", "".join(root.itertext()))
            self.assertNotIn("nan", svg.lower())

    def test_bad_clock_gap_or_missing_data(self):
        for text in ["", "time,time\n0,1\n1,2\n", self.header + "0,1,4\n0.002,2,-2\n",
                     self.header + "0,1,4\n0.001,2\n", self.header + "0,1,4\n0.001,2,nan\n"]:
            with self.subTest(text=text), self.assertRaises(ValueError):
                self.read(text)

    def test_source_time_and_units_before_resampling(self):
        plan = dict(source_columns=["time [s]", "force [N]"], max_source_period_error_s=1e-6, tail_samples=2)
        raw = self.root / "source.csv"
        text = "time [s],force [N]\n0,3\n0.001,4\n0.001999,-6\n"
        raw.write_text(text)
        result = source_statistics(raw, 0.001, plan)
        self.assertAlmostEqual(result["elapsed_minus_nominal_s"], -1e-6)
        self.assertEqual(result["tail"]["force [N]"]["mean"], -1)
        for bad in (text.replace("[N]", "[kN]"), text.replace("0.001999", "0.003")):
            raw.write_text(bad)
            with self.assertRaises(ValueError):
                source_statistics(raw, 0.001, plan)

    def test_repeated_role(self):
        (self.root / "dataset.toml").write_text('[machine]\n[[recording]]\nfile="a"\nmap="map"\n')
        (self.root / "validation.toml").write_text(
            'version=1\n[[case]]\nfile="a"\nrole="fit"\n[[case]]\nfile="a"\nrole="check"\n')
        with self.assertRaisesRegex(ValueError, "exactly one"):
            run(self.root, self.root / "cli")


if __name__ == "__main__":
    unittest.main()
