"""Today's lab setup (two base stations on adjacent walls, small flight box) versus
the final design, and the pre-takeoff fence check on planned targets.

    python -m unittest discover -s tests
"""
import importlib
import unittest

import numpy as np

from config import arena, lighthouse, site
from gcs.mission import Abort, build_sequence, validate_steps
from sim.lighthouse_model import GOOD, LighthouseModel


class TestTodayLayout(unittest.TestCase):
    def setUp(self):
        importlib.reload(lighthouse)   # back to what the config files say (today's lab)
        importlib.reload(arena)

    def tearDown(self):
        site.use_final_layout()

    def test_two_stations_and_box(self):
        self.assertEqual([(b['wall'], b['channel']) for b in lighthouse.configured()], [('W', 1), ('S', 2)])
        self.assertEqual(len(lighthouse.configured(plan=True)), 4)
        self.assertEqual(arena.fence_min()[:2], (-1.0, -1.0))
        self.assertEqual(arena.fence_max(), (1.0, 1.0, 1.5))

    def test_box_has_a_good_fix(self):
        m = LighthouseModel()
        pts = [(x, y, z) for x in np.arange(-0.9, 0.91, 0.3) for y in np.arange(-0.9, 0.91, 0.3)
               for z in (0.3, 0.5, 1.0, 1.4)]
        good = sum(m.quality(p)[0] == GOOD for p in pts) / len(pts)
        self.assertGreaterEqual(good, 0.95)

    def test_one_drone_sequences_fit_and_four_drone_line_is_refused(self):
        start = [(-0.5, 0.0, 0.0)]
        for seq in ('hover', 'show', 'sync'):
            validate_steps(build_sequence(seq, 1), 1, starts=start)
        four = [(-0.7, y, 0.0) for y in (-0.75, -0.25, 0.25, 0.75)]
        with self.assertRaises(Abort):
            validate_steps(build_sequence('show', 4), 4, starts=four)

    def test_final_layout_switch(self):
        site.use_final_layout()
        self.assertEqual(len(lighthouse.configured()), 4)
        self.assertIsNone(arena.FLIGHT_BOX)


if __name__ == '__main__':
    unittest.main()
