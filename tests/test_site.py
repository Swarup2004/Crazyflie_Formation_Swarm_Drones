"""Today's lab setup (two base stations on adjacent walls, small flight box) versus
the final design, and the pre-takeoff fence check on planned targets.

    python -m unittest discover -s tests
"""
import importlib
import unittest

import numpy as np

from config import arena, lighthouse, site
from gcs.mission import Abort, build_sequence, validate_steps
from sim.lighthouse_model import GOOD, LighthouseModel, WEAK


class TestTodayLayout(unittest.TestCase):
    def setUp(self):
        importlib.reload(lighthouse)   # back to what the config files say (today's lab)
        importlib.reload(arena)

    def tearDown(self):
        site.use_final_layout()

    def test_two_stations_and_box(self):
        self.assertEqual(sorted((b['wall'], b['channel']) for b in lighthouse.configured()), [('E', 3), ('N', 1), ('W', 2)])
        self.assertEqual(len(lighthouse.configured(plan=True)), 4)
        self.assertEqual(arena.fence_min()[:2], (-1.8, -1.5))
        self.assertEqual(arena.fence_max(), (1.8, 1.5, 2.0))

    def test_box_has_a_good_fix(self):
        m = LighthouseModel()
        pts = [(x, y, z) for x in np.arange(-0.9, 0.91, 0.3) for y in np.arange(-0.9, 0.91, 0.3)
               for z in (0.3, 0.5, 1.0, 1.4)]
        levels = [m.quality(p)[0] for p in pts]
        # The real stations hang at 4 m, so the far low corners are past the 5 m
        # "confident" range: weak there, but both stations are still in use.
        self.assertTrue(all(k in (GOOD, WEAK) for k in levels))
        self.assertEqual(m.quality((0.0, 0.0, 0.5))[0], GOOD)
        self.assertTrue(all(m.quality(p)[0] == GOOD for p in pts if p[2] == 1.4))

    def test_one_drone_sequences_fit_and_four_drone_show_fits(self):
        # Since 29 Nov (3 stations, bigger flight box) the 4-drone show fits the lab box.
        start = [(-0.5, 0.0, 0.0)]
        for seq in ('hover', 'show', 'sync'):
            validate_steps(build_sequence(seq, 1), 1, starts=start)
        four = [(-0.7, y, 0.0) for y in (-0.75, -0.25, 0.25, 0.75)]
        validate_steps(build_sequence('show', 4), 4, starts=four)
        validate_steps(build_sequence('short', 4), 4, starts=four)

    def test_three_drone_show_fits_the_box(self):
        # Floor marks, named directly in world axes since 9 Nov.
        starts = [(-0.5, 0.5, 0.0), (-0.5, -0.5, 0.0), (0.5, 0.0, 0.0)]
        steps = build_sequence('show', 3)
        self.assertEqual([s.name for s in steps],
                         ['line', 'triangle', 'vertical_triangle', 'rotating_triangle', 'line'])
        validate_steps(steps, 3, starts=starts)
        m = LighthouseModel()
        for s in steps:
            for t in (0.0, 4.0, 8.0):
                for p in s.shape.positions(t):
                    self.assertIn(m.quality(p)[0], (GOOD, WEAK))

    def test_final_layout_switch(self):
        site.use_final_layout()
        self.assertEqual(len(lighthouse.configured()), 4)
        self.assertIsNone(arena.FLIGHT_BOX)


if __name__ == '__main__':
    unittest.main()
