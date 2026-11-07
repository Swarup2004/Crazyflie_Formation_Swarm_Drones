"""CBF filter and safety monitor tests.

    python -m unittest discover -s tests
"""
from config.site import use_final_layout
use_final_layout()   # tests check the final 4-station design
import unittest

import numpy as np

from config import arena
from gcs.planner.cbf import CBFFilter
from gcs.safety import HOVER, LAND, SafetyMonitor, ellipsoid_metric
from gcs.state_server import StateServer


def integrate(cbf, r, goal, steps=600, dt=0.05):
    """Single integrator with a P controller to the goal, filtered by the CBF."""
    min_h = float('inf')
    for _ in range(steps):
        u_nom = np.clip(1.0 * (goal - r), -arena.V_MAX, arena.V_MAX)
        u, info = cbf.filter(r, u_nom)
        r = r + u * dt
        min_h = min(min_h, min(cbf.h_pairs(r).values(), default=float('inf')))
    return r, min_h


class TestCBF(unittest.TestCase):
    def test_head_on_swap_stays_safe_and_finishes(self):
        cbf = CBFFilter()
        r = np.array([[-1.0, 0, 1.2], [1.0, 0, 1.2]])
        goal = r[::-1].copy()
        r_end, min_h = integrate(cbf, r, goal)
        self.assertGreaterEqual(min_h, -1e-6)            # never inside the keep-out
        np.testing.assert_allclose(r_end, goal, atol=0.05)  # the nudge avoids a deadlock

    def test_four_cross_through_centre(self):
        cbf = CBFFilter()
        h = 0.5
        r = np.array([[h, h, 1.2], [-h, h, 1.2], [-h, -h, 1.2], [h, -h, 1.2]])
        goal = -r + [0, 0, 2.4]
        r_end, min_h = integrate(cbf, r, goal, steps=1200)
        self.assertGreaterEqual(min_h, -1e-6)
        np.testing.assert_allclose(r_end, goal, atol=0.05)

    def test_vertical_stack_is_stopped(self):
        cbf = CBFFilter(nudge=0.0)
        r = np.array([[0.0, 0, 1.0], [0.0, 0, 2.0]])
        goal = np.array([[0.0, 0, 1.0], [0.0, 0, 1.1]])    # second drone tries to sit on the first
        _, min_h = integrate(cbf, r, goal)
        self.assertGreaterEqual(min_h, -1e-6)

    def test_geofence_holds(self):
        cbf = CBFFilter()
        r = np.array([[0.0, 0, 1.2]])
        goal = np.array([[10.0, 0, 1.2]])                    # far outside the arena
        r_end, _ = integrate(cbf, r, goal)
        self.assertLessEqual(r_end[0, 0], arena.fence_max()[0] + 1e-3)

    def test_zero_input_always_feasible(self):
        cbf = CBFFilter()
        rng = np.random.default_rng(3)
        for _ in range(200):
            r = rng.uniform([-2, -2, 0.6], [2, 2, 2.2], (4, 3))
            if min(cbf.h_pairs(r).values()) < 0:
                continue
            A, b = cbf.constraints(r)
            self.assertTrue(np.all(A @ np.zeros(12) - b >= -1e-12))

    def test_solve_time(self):
        cbf = CBFFilter()
        r = np.array([[-0.3, 0, 1.2], [0.3, 0, 1.2], [0, 0.3, 1.2], [0, -0.3, 1.2]])
        u_nom = -r + [0, 0, 1.2]
        _, info = cbf.filter(r, u_nom)
        self.assertTrue(info['active'])
        self.assertLess(info['solve_ms'], arena.CONTROL_PERIOD * 1000)


class TestMonitor(unittest.TestCase):
    def setUp(self):
        self.t = 0.0
        self.state = StateServer(['a', 'b'], lambda: self.t)
        self.mon = SafetyMonitor()

    def feed(self, pa, pb, vbat=4.0):
        self.state.update('a', pos=pa, vbat=vbat)
        self.state.update('b', pos=pb, vbat=vbat)

    def kinds(self, setpoints=None):
        return {v.kind: v.action for v in self.mon.check(self.state.snapshot(), self.t, ['a', 'b'],
                                                          setpoints=setpoints)}

    def test_ok(self):
        self.feed([0, 0, 1], [1, 0, 1])
        self.assertEqual(self.kinds(), {})

    def test_separation_uses_ellipsoid(self):
        # 0.25 m apart vertically is inside R_Z = 0.30, 0.25 m sideways is outside R_XY = 0.15
        self.assertLess(ellipsoid_metric([0, 0, 1], [0, 0, 1.25]), 1)
        self.assertGreater(ellipsoid_metric([0, 0, 1], [0.25, 0, 1]), 1)
        self.feed([0, 0, 1], [0, 0, 1.25])
        self.assertEqual(self.kinds().get('separation'), HOVER)

    def test_geofence(self):
        self.feed([0, 0, 1], [arena.fence_max()[0] + 0.1, 0, 1])
        self.assertEqual(self.kinds().get('geofence'), LAND)

    def test_link_timeout(self):
        self.feed([0, 0, 1], [1, 0, 1])
        self.t = arena.LINK_TIMEOUT + 0.01
        self.state.update('a', pos=[0, 0, 1])
        self.assertEqual(self.kinds().get('link'), LAND)

    def test_battery_needs_several_samples(self):
        for i in range(self.mon.low_battery_samples):
            self.feed([0, 0, 1], [1, 0, 1], vbat=3.0)
            k = self.kinds()
            if i < self.mon.low_battery_samples - 1:
                self.assertNotIn('battery', k)
        self.assertEqual(k.get('battery'), LAND)

    def test_jump(self):
        self.feed([0, 0, 1], [1, 0, 1])
        self.feed([0.5, 0, 1], [1, 0, 1])
        self.assertEqual(self.kinds().get('jump'), LAND)

    def test_tracking(self):
        sp = {'a': [0, 0, 1], 'b': [1, 0, 1]}
        for _ in range(self.mon.track_samples):
            self.feed([0, 0, 1], [1.5, 0, 1])               # b is 0.5 m from its setpoint
            k = self.kinds(sp)
        self.assertEqual(k.get('tracking'), LAND)


if __name__ == '__main__':
    unittest.main()
