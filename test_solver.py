"""Offline tests using only model-generated poses and the saved scorecard."""
import csv
from pathlib import Path
import unittest

import numpy as np

from demo import targets
from rs00_ik import HOME, MotionIK, ReserveIK, TrackingMiss
from rs00_ik.adaptive import aligned
from rs00_ik.recovery import STEP


class SolverTests(unittest.TestCase):
    def test_tracking(self):
        for profile in (ReserveIK, MotionIK):
            with self.subTest(profile=profile.__name__):
                prev = next(targets())
                solver = profile(HOME, prev, {})
                self.addCleanup(solver.close)
                for goal in targets():
                    old = solver.q
                    before = goal.copy()
                    result = solver.step(goal, prev, .005)
                    np.testing.assert_array_equal(goal, before)
                    self.assertTrue(result.exact)
                    self.assertGreaterEqual(result.body_mm, 20.)
                    self.assertGreaterEqual(result.hands_mm, 5.)
                    self.assertLessEqual(result.reach_mm, 570.)
                    self.assertGreaterEqual(result.wrist_margin, -1e-8)
                    if old is None:
                        self.assertTrue(aligned(result.q))
                    else:
                        self.assertTrue(np.all(abs(result.q - old) <= STEP + 1e-8))
                    prev = goal

    def test_invalid_target_stops_stream(self):
        goal = next(targets())
        solver = ReserveIK(HOME, goal, {})
        self.addCleanup(solver.close)
        before = solver.step(goal, goal, .005).q.copy()
        invalid = goal.copy()
        invalid[0, 0, 3] = np.nan
        with self.assertRaises(ValueError):
            solver.step(invalid, goal, .005)
        np.testing.assert_array_equal(solver.q, before)
        with self.assertRaises(RuntimeError):
            solver.step(goal, goal, .005)

    def test_unreachable_target_rejected(self):
        goal = next(targets())
        solver = ReserveIK(HOME, goal, {})
        self.addCleanup(solver.close)
        solver.step(goal, goal, .005)
        far = goal.copy()
        far[:, 0, 3] += 2.
        with self.assertRaises(TrackingMiss):
            solver.step(far, goal, .005)
        self.assertTrue(solver.stopped)

    def test_saved_scores(self):
        with (Path(__file__).parent / "docs/flip307.csv").open() as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(len(rows), 307)
        self.assertEqual(len({r["episode"] for r in rows}), 307)
        previous = set()
        for name, expected in (("p1", 25), ("adaptive", 56), ("reserve", 58)):
            passed = {r["episode"] for r in rows if r[name + "_stage"] == "PASS"}
            self.assertEqual(len(passed), expected)
            self.assertTrue(previous <= passed)
            previous = passed
        self.assertEqual(sum(r["reserve_path"] == "PASS" for r in rows), 54)
        self.assertEqual(sum(bool(r["paths_passed_by"]) for r in rows), 57)
