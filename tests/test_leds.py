"""LED behaviour: dark in flight, red on the drone that caused a safety stop, and an
LED problem can never get in the way of landing.

    python -m unittest discover -s tests
"""
from config.site import use_final_layout
use_final_layout()
import contextlib
import io
import tempfile
import types
import unittest
from unittest import mock

from config import arena
from gcs.faults import parse
from gcs.mission import Mission, build_sequence
from gcs.swarm_manager import CrazyflieSwarm, GroundOnly
from scripts import cf_common
from sim.sim_swarm import SimSwarm

cf_common.LOGS_DIR = tempfile.mkdtemp(prefix='crazyformation_test_logs_')
NAMES = ['cf1', 'cf2', 'cf3']


def fly(sim, faults=()):
    m = Mission(sim, NAMES, tag='test_leds', faults=faults, out=lambda *a: None)
    with contextlib.redirect_stdout(io.StringIO()):
        return m.run(build_sequence('hover', len(NAMES), 2.0))


class BrokenLeds(SimSwarm):
    def set_leds(self, modes):
        raise RuntimeError('led failure')


class FakeCf:
    def __init__(self, has_led=True):
        self.sent = []
        lookup = lambda name: object() if has_led and name == 'led.bitmask' else None
        self.param = types.SimpleNamespace(toc=types.SimpleNamespace(get_element_by_complete_name=lookup),
                                           set_value=lambda name, value: self.sent.append((name, value)))


def real_swarm(**cfs):
    s = CrazyflieSwarm()
    s.links = {n: types.SimpleNamespace(cf=cf) for n, cf in cfs.items()}
    s.names = list(cfs)
    return s


class TestMissionLeds(unittest.TestCase):
    def test_clean_flight_goes_dark_then_back_to_normal(self):
        with mock.patch.object(arena, 'LED_IN_FLIGHT', 'quiet'):
            sim = SimSwarm(names=NAMES, seed=1)
            self.assertEqual(fly(sim)['outcome'], 'completed')
        self.assertEqual([set(h.values()) for h in sim.led_history], [{'normal'}, {'quiet'}, {'normal'}])

    def test_blink_in_flight_toggles_red_then_back_to_normal(self):
        with mock.patch.object(arena, 'LED_IN_FLIGHT', 'blink'):
            sim = SimSwarm(names=NAMES, seed=1)
            self.assertEqual(fly(sim)['outcome'], 'completed')
        modes = [next(iter(set(h.values()))) for h in sim.led_history]
        self.assertIn('show', modes)
        self.assertIn('quiet', modes[2:])
        self.assertEqual(modes[-1], 'normal')

    def test_safety_stop_lights_only_the_faulty_drone(self):
        sim = SimSwarm(names=NAMES, seed=1)
        s = fly(sim, faults=[parse('battery:cf2@6')])
        self.assertIn('safety stop', s['outcome'])
        self.assertEqual(sim.led_history[-1], {'cf1': 'normal', 'cf2': 'fault', 'cf3': 'normal'})

    def test_broken_leds_do_not_stop_the_flight(self):
        self.assertEqual(fly(BrokenLeds(names=NAMES, seed=1))['outcome'], 'completed')


class TestRealBackendLeds(unittest.TestCase):
    def test_values_sent(self):
        cf = FakeCf()
        real = real_swarm(cf1=cf)
        real.set_leds({'cf1': 'quiet'})
        real.set_leds({'cf1': 'fault'})
        real.set_leds({'cf1': 'normal'})
        self.assertEqual(cf.sent, [('led.bitmask', str(arena.LED_QUIET)), ('led.bitmask', str(arena.LED_FAULT)),
                                   ('led.bitmask', str(arena.LED_NORMAL))])

    def test_old_firmware_without_the_setting_is_skipped(self):
        cf = FakeCf(has_led=False)
        real_swarm(cf1=cf).set_leds({'cf1': 'quiet'})
        self.assertEqual(cf.sent, [])

    def test_ground_test_still_sends_leds(self):
        cf = FakeCf()
        GroundOnly(real_swarm(cf1=cf)).set_leds({'cf1': 'fault'})
        self.assertEqual(cf.sent, [('led.bitmask', str(arena.LED_FAULT))])


if __name__ == '__main__':
    unittest.main()
