"""3D console tests (headless): replay drawing, and the live controls driven the
way a person would click them.

    python -m unittest discover -s tests
"""
from config.site import use_final_layout
use_final_layout()   # tests check the final 4-station design
import contextlib
import io
import tempfile
import time
import types
import unittest

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

from gcs.mission import Mission, build_sequence  # noqa: E402
from scripts import cf_common, view3d  # noqa: E402
from sim.sim_swarm import SimSwarm  # noqa: E402

cf_common.LOGS_DIR = tempfile.mkdtemp(prefix='crazyformation_test_logs_')


def args(**kw):
    base = dict(drones=4, seed=1, speed=1.0, inject=[], sequence=None, no_cbf=False, hold=None, save=None)
    base.update(kw)
    return types.SimpleNamespace(**base)


def run_until(console, cond, timeout=30):
    end = time.monotonic() + timeout
    while not cond() and time.monotonic() < end:
        console.tick(0)
        time.sleep(0.02)
    return cond()


class TestReplay(unittest.TestCase):
    def test_replay_plays_to_the_end(self):
        sim = SimSwarm(names=['cf1', 'cf2'])
        m = Mission(sim, ['cf1', 'cf2'], tag='test_view', out=lambda *a: None)
        with contextlib.redirect_stdout(io.StringIO()):
            s = m.run(build_sequence('show', 2, 1.0))
        fig = plt.figure()
        c = view3d.Console(fig, args(speed=8.0), replay=view3d.load_replay(s['files']['csv'][:-4] + '_summary.json'))
        for _ in range(len(c.frames)):
            c.tick(0)
        self.assertEqual(c.k, len(c.frames) - 1)
        self.assertIn('Outcome: completed', c.scene.info.get_text())
        c.on_slider(0.5)                                   # scrub back to the middle
        c.tick(0)
        self.assertEqual(c.k, round(0.5 * (len(c.frames) - 1)))
        plt.close(fig)


class TestLiveControls(unittest.TestCase):
    def test_manual_flight_with_buttons(self):
        fig = plt.figure()
        with contextlib.redirect_stdout(io.StringIO()):
            c = view3d.Console(fig, args(), live=view3d.LiveSource(args()))
            c.live.sim.speed = 40.0
            c.on_start(None)                                   # Take off
            self.assertTrue(run_until(c, lambda: c.live.mission.now_step == 'hover'))
            c.on_command('square')
            self.assertTrue(run_until(c, lambda: c.live.mission.now_step == 'square'
                                      and c.live.mission.now_phase == 'hold'))
            c.on_play(None)                                    # pause: the clock stops
            t0 = c.live.sim.t
            time.sleep(0.2)
            self.assertEqual(c.live.sim.t, t0)
            c.on_slider(0.2)                                   # look back while paused
            c.tick(0)
            self.assertLess(c.frames[c.k]['t'], t0)
            c.on_play(None)                                    # resume: back to live
            c.on_command('tetrahedron')
            self.assertTrue(run_until(c, lambda: c.live.mission.now_step == 'tetrahedron'
                                      and c.live.mission.now_phase == 'hold'))
            c.on_command('land')
            self.assertTrue(run_until(c, lambda: c.live.summary is not None))
        self.assertEqual(c.live.summary['outcome'], 'completed')
        done = [s['step'] for s in c.live.summary['steps']]
        self.assertEqual(done, ['hover', 'square', 'tetrahedron'])
        self.assertGreaterEqual(c.live.sim.min_true_metric, 1.0)
        plt.close(fig)

    def test_fault_button_lands_everyone(self):
        fig = plt.figure()
        with contextlib.redirect_stdout(io.StringIO()):
            c = view3d.Console(fig, args(), live=view3d.LiveSource(args()))
            c.live.sim.speed = 40.0
            c.on_start(None)
            self.assertTrue(run_until(c, lambda: c.live.mission.now_step == 'hover'))
            c.on_fault('lighthouse')
            self.assertTrue(run_until(c, lambda: c.live.summary is not None))
        self.assertIn('Lighthouse', c.live.summary['outcome'])
        plt.close(fig)


if __name__ == '__main__':
    unittest.main()
