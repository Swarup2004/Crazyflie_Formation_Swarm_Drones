"""Planner tests: shapes, Hungarian assignment, synchronized min-jerk moves.

    python -m unittest discover -s tests
"""
from config.site import use_final_layout
use_final_layout()   # tests check the final 4-station design
import itertools
import unittest

import numpy as np

from config import arena
from gcs.planner import assign, make_shape, plan_move
from gcs.planner.shapes import SHAPES
from gcs.planner.trajectory import PEAK_ACC, PEAK_VEL, SyncMove


class TestShapes(unittest.TestCase):
    def test_every_shape_has_safe_slots(self):
        m = arena.CBF_MARGIN
        for name in SHAPES:
            s = make_shape(name, 4)
            self.assertEqual(s.positions().shape, (4, 3))
            self.assertGreater(s.min_pair_metric(arena.R_XY + m, arena.R_Z + m), 1.0, name)

    def test_shapes_inside_geofence(self):
        lo, hi = np.array(arena.fence_min()), np.array(arena.fence_max())
        for name in SHAPES:
            p = make_shape(name, 4).positions()
            self.assertTrue(np.all(p > lo) and np.all(p < hi), name)

    def test_tetrahedron_is_3d_and_regular(self):
        p = make_shape('tetrahedron', 4).positions()
        self.assertGreater(np.ptp(p[:, 2]), 0.5)
        edges = [np.linalg.norm(p[i] - p[j]) for i, j in itertools.combinations(range(4), 2)]
        self.assertAlmostEqual(min(edges), max(edges), places=9)
        self.assertAlmostEqual(edges[0], arena.SHOW_SCALE, places=9)

    def test_rotating_square_moves(self):
        s = make_shape('rotating_square', 4)
        self.assertTrue(s.dynamic)
        p0, p1 = s.positions(0.0), s.positions(1.0)
        self.assertGreater(np.max(np.linalg.norm(p1 - p0, axis=1)), 0.1)
        # velocity is the derivative of position
        dt = 1e-5
        num = (s.positions(0.5 + dt) - s.positions(0.5)) / dt
        np.testing.assert_allclose(s.velocities(0.5), num, atol=1e-4)

    def test_square_needs_four(self):
        with self.assertRaises(ValueError):
            make_shape('square', 3)


class TestAssignment(unittest.TestCase):
    def test_matches_brute_force(self):
        rng = np.random.default_rng(0)
        for _ in range(50):
            a = rng.uniform(-2, 2, (4, 3))
            b = rng.uniform(-2, 2, (4, 3))
            order, cost, _ = assign(a, b)
            best = min(sum(np.sum((a[i] - b[p[i]]) ** 2) for i in range(4))
                       for p in itertools.permutations(range(4)))
            self.assertAlmostEqual(cost, best, places=9)
            self.assertEqual(sorted(order.tolist()), [0, 1, 2, 3])

    def test_plan_time_under_100ms(self):
        a = make_shape('line', 4).positions()
        b = make_shape('tetrahedron', 4).positions()
        _, _, info = plan_move(a, b)
        self.assertLess(info['plan_ms'], 100.0)          # FR5


class TestTrajectory(unittest.TestCase):
    def test_all_arrive_together_within_limits(self):
        a = make_shape('line', 4).positions()
        b = make_shape('diamond', 4).positions()
        move, order, info = plan_move(a, b)
        p0, v0 = move.at(0.0)
        p1, v1 = move.at(move.T)
        np.testing.assert_allclose(p0, a)
        np.testing.assert_allclose(p1, b[order])
        np.testing.assert_allclose(v0, 0, atol=1e-12)
        np.testing.assert_allclose(v1, 0, atol=1e-12)
        dist = np.max(np.linalg.norm(b[order] - a, axis=1))
        self.assertLessEqual(PEAK_VEL * dist / move.T, arena.V_MAX + 1e-9)
        self.assertLessEqual(PEAK_ACC * dist / move.T ** 2, arena.A_MAX + 1e-9)

    def test_sampled_speed_and_accel(self):
        move = SyncMove(np.zeros((1, 3)), np.array([[2.0, 0, 0]]), 6.0)
        ts = np.linspace(0, 6, 6001)
        v = np.array([move.at(t)[1][0, 0] for t in ts])
        acc = np.diff(v) / np.diff(ts)
        self.assertAlmostEqual(v.max(), PEAK_VEL * 2 / 6, places=3)
        self.assertAlmostEqual(np.abs(acc).max(), PEAK_ACC * 2 / 36, places=2)


if __name__ == '__main__':
    unittest.main()
