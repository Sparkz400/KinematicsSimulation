"""Tests of the comparison helpers of check_fmu.py: a NaN must fail, not pass. The script needs fmpy and parses its
command line when imported, so only its constant and two functions are taken from its source.

    python -m unittest tools/test_check_fmu.py
"""
import ast, pathlib, unittest

import numpy as np

source = (pathlib.Path(__file__).parent / "check_fmu.py").read_text(encoding="utf-8")
wanted = [n for n in ast.parse(source).body
          if (isinstance(n, ast.FunctionDef) and n.name in ("rel_err", "within"))
          or (isinstance(n, ast.Assign) and getattr(n.targets[0], "id", "") == "REL_TOL")]
namespace = {"np": np}
exec(compile(ast.Module(body=wanted, type_ignores=[]), "check_fmu.py", "exec"), namespace)
rel_err, within = namespace["rel_err"], namespace["within"]


class Helpers(unittest.TestCase):
    def test_equal_and_close_pass(self):
        # peak of c is 2, largest deviation 1e-10: 5e-11 against the tolerance 1e-8
        self.assertAlmostEqual(rel_err([1.0, 2.0 + 1e-10], [1.0, 2.0]), 5e-11, places=15)
        self.assertTrue(within(rel_err([1.0, 2.0 + 1e-10], [1.0, 2.0])))
        self.assertTrue(within(0.0))

    def test_a_deviation_over_the_tolerance_fails(self):
        self.assertFalse(within(rel_err([1.0, 2.0 + 1e-6], [1.0, 2.0])))

    def test_nan_fails_wherever_it_is(self):
        nan = float("nan")
        self.assertFalse(within(nan))
        for f, c in (([nan, 1.0], [1.0, 1.0]), ([1.0, 1.0], [nan, 1.0]), ([nan], [nan])):
            self.assertEqual(rel_err(f, c), float("inf"))
            self.assertFalse(within(rel_err(f, c)))
        # The old arithmetic: a NaN is not above the tolerance, and max() keeps the number before it.
        self.assertFalse(nan > 1e-8)
        self.assertEqual(max(0.0, nan), 0.0)

    def test_infinity_fails(self):
        self.assertFalse(within(rel_err([float("inf")], [1.0])))


if __name__ == "__main__":
    unittest.main()
