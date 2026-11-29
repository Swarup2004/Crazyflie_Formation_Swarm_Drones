"""The nose heading comes from config/arena.py NOSE_YAW_DEG (0 = +x since 20 Nov, 90 = +y). takeoff, land and kalman.initialYaw take
radians and send_position_setpoint takes degrees, so a mix-up here would spin the drones.

    python -m unittest discover -s tests
"""
import math
import types
import unittest
from unittest import mock

import numpy as np

from config import arena
from gcs.swarm_manager import CrazyflieSwarm
from scripts import cf_common, lh_calibrate


def real_swarm():
    s = CrazyflieSwarm()
    s.links = {'cf1': types.SimpleNamespace(cf=mock.MagicMock())}
    s.names = ['cf1']
    s.starts = {'cf1': (0.1, 0.2, 0.03)}
    return s, s.links['cf1'].cf


class TestNoseYaw(unittest.TestCase):
    def test_value(self):
        self.assertIn(arena.NOSE_YAW_DEG, (0.0, 90.0))
        self.assertAlmostEqual(arena.NOSE_YAW_RAD, math.radians(arena.NOSE_YAW_DEG))

    def test_takeoff_and_land_use_radians(self):
        s, cf = real_swarm()
        s.takeoff(['cf1'], 0.5, 2.5)
        s.land(['cf1'], 2.0)
        self.assertAlmostEqual(cf.high_level_commander.takeoff.call_args.kwargs['yaw'], arena.NOSE_YAW_RAD)
        self.assertAlmostEqual(cf.high_level_commander.land.call_args.kwargs['yaw'], arena.NOSE_YAW_RAD)

    def test_position_setpoint_uses_degrees(self):
        s, cf = real_swarm()
        s.send_setpoints({'cf1': (0.5, 0.0, 0.5)})
        self.assertEqual(cf.commander.send_position_setpoint.call_args.args[3], arena.NOSE_YAW_DEG)

    def test_estimator_gets_the_heading_before_its_reset(self):
        cf = mock.MagicMock()
        cf.param.toc.get_element_by_complete_name.return_value = None
        scf = types.SimpleNamespace(cf=cf)
        with mock.patch.object(cf_common, 'SyncLogger', side_effect=RuntimeError('stop here')), \
                mock.patch.object(cf_common.time, 'sleep'):
            with self.assertRaises(RuntimeError):
                cf_common.reset_and_wait_for_estimator(scf)
        calls = [c.args for c in cf.param.set_value.call_args_list]
        names = [c[0] for c in calls]
        self.assertAlmostEqual(float(dict(calls)['kalman.initialYaw']), arena.NOSE_YAW_RAD)
        self.assertLess(names.index('kalman.initialYaw'), names.index('kalman.resetEstimation'))

    def test_calibration_sensors_turn_with_the_nose(self):
        # A sensor ahead of the deck centre in the drone's frame points along the nose in the world.
        ahead = np.array([1.0, 0.0, 0.0])
        nose = [math.cos(arena.NOSE_YAW_RAD), math.sin(arena.NOSE_YAW_RAD), 0.0]
        self.assertTrue(np.allclose(lh_calibrate.DRONE_TO_WORLD @ ahead, nose))


if __name__ == '__main__':
    unittest.main()
