"""End-to-end tests: the full mission loop on the simulator, including failure
injection. These are the acceptance checks for FR4, FR5, FR6 in simulation.

    python -m unittest discover -s tests
"""
from config.site import use_final_layout
use_final_layout()   # tests check the final 4-station design
import contextlib
import io
import tempfile
import unittest

from config import arena
from scripts import cf_common
from gcs.mission import Mission, build_sequence
from sim.sim_swarm import SimSwarm

# Test logs go to a temporary folder, never to logs/ (no mixing with real flight data).
cf_common.LOGS_DIR = tempfile.mkdtemp(prefix='crazyformation_test_logs_')

NAMES = ['cf1', 'cf2', 'cf3', 'cf4']


def run(sequence='show', names=NAMES, use_cbf=True, faults=(), hold=2.0, seed=1):
    sim = SimSwarm(names=names, seed=seed)
    m = Mission(sim, names, use_cbf=use_cbf, tag=f'test_{sequence}', faults=faults, out=lambda *a: None)
    with contextlib.redirect_stdout(io.StringIO()):
        s = m.run(build_sequence(sequence, len(names), hold))
    return s, sim


class TestMissionSim(unittest.TestCase):
    def test_full_show(self):
        s, sim = run('show')
        self.assertEqual(s['outcome'], 'completed')
        self.assertEqual(s['transitions_completed'], 6)                 # >= 5 transitions, 4 shapes + 3D
        self.assertGreaterEqual(sim.min_true_metric, 1.0)              # 0 breaches
        self.assertLess(s['plan_ms_max'], 100)                         # FR5
        self.assertLessEqual(s['arrival_spread_max_s'], 0.5)           # FR5
        self.assertLessEqual(s['hold_rms_max_m'], 0.05)                # formation accuracy
        self.assertLessEqual(s['telemetry_age_ms']['p95'], 50)          # FR3

    def test_cross_with_cbf_is_safe(self):
        s, sim = run('cross')
        self.assertEqual(s['outcome'], 'completed')
        self.assertGreaterEqual(sim.min_true_metric, 1.0)
        self.assertGreater(s['cbf']['active_cycles'], 0)

    def test_cross_without_cbf_is_not(self):
        s, sim = run('cross', use_cbf=False)
        self.assertTrue(s['outcome'].startswith('aborted: safety stop'))
        self.assertEqual(s['safety_events'][0]['kind'], 'separation')
        self.assertLess(sim.min_true_metric, 1.0)        # the monitor alone is too late

    def test_two_drones(self):
        s, sim = run('show', names=['cf1', 'cf2'])
        self.assertEqual(s['outcome'], 'completed')

    def test_sync(self):
        s, _ = run('sync')
        self.assertEqual(s['outcome'], 'completed')
        self.assertLessEqual(s['arrival_spread_max_s'], 0.5)

    def _fault(self, kind, at=20.0):
        s, sim = run('show', faults=[(kind, 'cf2', at)])
        self.assertTrue(s['outcome'].startswith('aborted: safety stop'), s['outcome'])
        self.assertGreaterEqual(sim.min_true_metric, 1.0)
        return s, sim

    def test_fault_link(self):
        s, sim = self._fault('link')
        ev = s['safety_events'][0]
        self.assertEqual(ev['kind'], 'link')
        # event times and fault times both count from the run start: detected within
        # the link timeout plus one telemetry period and one control cycle
        self.assertLessEqual(ev['t'] - 20.0, arena.LINK_TIMEOUT + 0.11)
        # every OTHER drone landed
        for n in ['cf1', 'cf3', 'cf4']:
            self.assertEqual(sim.all[n].mode, 'ground')

    def test_fault_battery(self):
        s, _ = self._fault('battery')
        self.assertEqual(s['safety_events'][0]['kind'], 'battery')

    def test_fault_flyaway(self):
        s, _ = self._fault('flyaway')
        self.assertEqual(s['safety_events'][0]['kind'], 'tracking')

    def test_fault_jump(self):
        s, _ = self._fault('jump')
        self.assertEqual(s['safety_events'][0]['kind'], 'jump')


class TestGroundMode(unittest.TestCase):
    def test_nothing_reaches_the_drones(self):
        from gcs.swarm_manager import GroundOnly
        sim = SimSwarm(names=NAMES)
        g = GroundOnly(sim)
        m = Mission(g, NAMES, tag='test_ground', faults=[('link', 'cf2', 15.0)], out=lambda *a: None)
        with contextlib.redirect_stdout(io.StringIO()):
            s = m.run(build_sequence('show', 4, 1.0))
        self.assertTrue(all(d.mode == 'ground' for d in sim.all.values()))    # never took off
        self.assertGreater(g.swallowed['setpoints'], 0)
        self.assertEqual(s['safety_events'][0]['kind'], 'link')               # detection still works
        self.assertEqual(g.swallowed['land'], 1)


if __name__ == '__main__':
    unittest.main()
