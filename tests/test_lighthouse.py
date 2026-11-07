"""Lighthouse model tests: visibility rules, estimate quality, Lighthouse-loss
safety check, and that the planned layout covers every shape.

    python -m unittest discover -s tests
"""
from config.site import use_final_layout
use_final_layout()   # tests check the final 4-station design
import contextlib
import io
import tempfile
import unittest

import numpy as np

from config import arena, lighthouse
from gcs.mission import Mission, build_sequence
from gcs.planner.shapes import SHAPES, make_shape
from gcs.safety import LAND, SafetyMonitor
from gcs.state_server import StateServer
from scripts import cf_common
from sim.lighthouse_model import GOOD, NONE, SINGLE, WEAK, EstimateError, LighthouseModel
from sim.sim_swarm import SimSwarm

cf_common.LOGS_DIR = tempfile.mkdtemp(prefix='crazyformation_test_logs_')


class TestVisibility(unittest.TestCase):
    def setUp(self):
        self.m = LighthouseModel()

    def test_planned_layout_loaded(self):
        self.assertEqual(len(lighthouse.configured()), 4)
        self.assertTrue(lighthouse.planned_only())

    def test_centre_sees_all_four(self):
        level, n, cross = self.m.quality((0, 0, 1.0))
        self.assertEqual((level, n), (GOOD, 4))
        self.assertGreater(cross, 30)

    def test_behind_or_above_a_base_station_is_not_seen(self):
        usable, _, _ = self.m.visibility((-2.9, 0.0, 3.5))      # above the west base station
        self.assertFalse(usable[0])

    def test_every_shape_slot_has_a_good_fix(self):
        for name in SHAPES:
            for p in make_shape(name, 4).positions(0.0):
                self.assertEqual(self.m.quality(p)[0], GOOD, name)

    def test_one_station_gives_single(self):
        one = LighthouseModel(stations=lighthouse.configured()[:1])
        self.assertEqual(one.quality((0, 0, 1.0))[0], SINGLE)

    def test_no_station_gives_none(self):
        self.assertEqual(LighthouseModel(stations=[]).quality((0, 0, 1.0))[0], NONE)


class TestEstimateError(unittest.TestCase):
    def test_good_fix_stays_small_and_none_drifts(self):
        rng = np.random.default_rng(0)
        good, blind = EstimateError(rng, 0.005), EstimateError(rng, 0.005)
        for _ in range(200):                                    # 10 s at 50 ms
            good.update(GOOD, 4, 0.05)
            blind.update(NONE, 0, 0.05)
        self.assertLess(np.linalg.norm(good.error), 0.03)
        self.assertGreater(np.linalg.norm(blind.error), 0.10)

    def test_weak_noisier_than_good(self):
        rng = np.random.default_rng(1)
        e_good, e_weak = [], []
        a, b = EstimateError(rng, 0.005), EstimateError(rng, 0.005)
        for _ in range(2000):
            a.update(GOOD, 4, 0.05)
            b.update(WEAK, 2, 0.05)
            e_good.append(np.linalg.norm(a.error))
            e_weak.append(np.linalg.norm(b.error))
        self.assertGreater(np.mean(e_weak), 1.5 * np.mean(e_good))


class TestLighthouseSafety(unittest.TestCase):
    def test_monitor_lands_after_loss_time(self):
        t = [0.0]
        st = StateServer(['a'], lambda: t[0])
        mon = SafetyMonitor()
        samples = int(arena.LH_LOST_TIME / (arena.TELEMETRY_PERIOD_MS / 1000))
        kinds = {}
        for i in range(samples):
            t[0] += 0.05
            st.update('a', pos=[0, 0, 1], n_bs=0)
            kinds = {v.kind: v.action for v in mon.check(st.snapshot(), t[0], ['a'])}
            if i < samples - 1:
                self.assertNotIn('lighthouse', kinds)
        self.assertEqual(kinds.get('lighthouse'), LAND)

    def test_injected_lighthouse_loss_lands_everyone(self):
        names = ['cf1', 'cf2', 'cf3', 'cf4']
        sim = SimSwarm(names=names, seed=3)
        m = Mission(sim, names, tag='test_lh', faults=[('lighthouse', 'cf2', 20.0)], out=lambda *a: None)
        with contextlib.redirect_stdout(io.StringIO()):
            s = m.run(build_sequence('show', 4, 2.0))
        self.assertEqual(s['safety_events'][0]['kind'], 'lighthouse')
        self.assertGreaterEqual(sim.min_true_metric, 1.0)


if __name__ == '__main__':
    unittest.main()
