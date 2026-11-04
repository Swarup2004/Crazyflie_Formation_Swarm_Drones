"""3D viewer tests (headless): the scene draws live and replayed frames.

    python -m unittest discover -s tests
"""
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


class TestView3D(unittest.TestCase):
    def test_replay_frames_draw(self):
        sim = SimSwarm(names=['cf1', 'cf2'])
        m = Mission(sim, ['cf1', 'cf2'], tag='test_view', out=lambda *a: None)
        with contextlib.redirect_stdout(io.StringIO()):
            s = m.run(build_sequence('show', 2, 1.0))
        src = view3d.ReplaySource(s['files']['csv'][:-4] + '_summary.json')
        fig = plt.figure()
        scene = view3d.Scene(fig, src.names, src.title)
        for k in (0, src.n // 2, src.n - 1):
            scene.update(src.frame(k))
        self.assertIn('Outcome: completed', scene.info.get_text())
        plt.close(fig)

    def test_live_source_runs_mission(self):
        args = types.SimpleNamespace(drones=1, seed=1, speed=40.0, inject=[], sequence='hover', no_cbf=False, hold=1.0)
        with contextlib.redirect_stdout(io.StringIO()):
            src = view3d.LiveSource(args)
            fig = plt.figure()
            scene = view3d.Scene(fig, src.names, src.title)
            src.start()
            deadline = time.monotonic() + 20
            while src.summary is None and time.monotonic() < deadline:
                time.sleep(0.05)
                scene.update(src.frame())
        self.assertEqual(src.summary['outcome'], 'completed')
        self.assertEqual(src.frame()['fix']['cf1'], 'good')
        plt.close(fig)


if __name__ == '__main__':
    unittest.main()
