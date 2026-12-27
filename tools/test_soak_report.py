import unittest

from soak_report import summarize


class SoakTest(unittest.TestCase):
    def setUp(self):
        # Scene A gains 2 bytes each round, scene B gains 4. Ignore the
        # first round's extra 1000 bytes. The paired median must be 3.
        self.rows, self.samples = [], []
        for i in range(6):
            r, m = divmod(i, 2)
            self.rows.append(dict(machine="ab"[m], round=1+r, elapsed_s=i+1,
                                  frames=12, samples=99, analysis="true", meshes=12+m,
                                  images=22, materials=17, median_ms=5, p95_ms=6,
                                  p99_ms=7, max_ms=8, load_ms=9))
            self.samples.append(dict(elapsed_ms=i*1000+800, handles=7, threads=8, working_bytes=4,
                                     private_bytes=1000 if not r else 10+m*100+r*(2+2*m)))

    def test_compare_like_scenes_only(self):
        report = summarize(self.rows, self.samples, 3, 2)
        self.assertEqual(report["median_paired_change"]["private_bytes"], 3)
        self.assertEqual(report["peak"]["private_bytes"], 1000)
        self.assertEqual(report["median_paired_change"]["meshes"], 0)

    def test_card_memory_is_compared_where_the_run_has_it(self):
        # Used stays at 50 while the blocks grow by 8 a round: blocks left behind, no leak.
        rows = [{**r, "card_used": 50, "card_reserved": 100 + 8 * int(r["round"])} for r in self.rows]
        change = summarize(rows, self.samples, 3, 2)["median_paired_change"]
        self.assertEqual((change["card_used"], change["card_reserved"]), (0, 8))

    def test_largest_private_growth_names_the_two_process_samples(self):
        # Warm round 2 has 12 and 114 bytes. Round 3 has 14 and
        # 118, so the largest positive change is +104 in 1 s.
        result = summarize(self.rows, self.samples, 3, 2)
        step = result["largest_private_growth"][0]
        self.assertEqual(step, dict(begin_ms=4800, end_ms=5800, private_bytes=104, working_bytes=0))

    def test_a_bad_clock_or_invalid_mark_cannot_confirm_the_run(self):
        for key, value in [("elapsed_s", "nan"), ("analysis", "t"), ("load_ms", "-1"), ("images", "-1")]:
            with self.subTest(key=key):
                rows = [*self.rows[:-1], {**self.rows[-1], key: value}]
                with self.assertRaises(ValueError):
                    summarize(rows, self.samples, 3, 2)

    def test_incomplete_or_incomparable_run(self):
        with self.assertRaises(ValueError):
            summarize(self.rows, self.samples[:-1], 3, 2)
        self.rows[-1]["machine"] = "a"
        with self.assertRaises(ValueError):
            summarize(self.rows, self.samples, 3, 2)
