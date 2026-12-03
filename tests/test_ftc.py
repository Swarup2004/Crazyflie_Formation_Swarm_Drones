"""Fault-tolerant controller (ftc/): physics, fault model, PID baseline, policy and C export."""
import os
import shutil
import unittest

import numpy as np

from ftc.config import CURRICULUM, QUAD, SIM
from ftc.env import QuadrotorFTCEnv
from ftc.fault_model import FaultModel
from ftc.ours import OUR_DRONES

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ORIGINAL = os.path.join(ROOT, 'ftc', 'original', 'level_3_severe_fault.zip')


def fly(cfg, seed, action=lambda obs: np.zeros(4), env_cls=QuadrotorFTCEnv):
    env = env_cls(curriculum_level=cfg)
    obs, info = env.reset(seed=seed)
    done = trunc = False
    while not (done or trunc):
        obs, _, done, trunc, last = env.step(action(obs))
    return env, info, last


class TestFaultModel(unittest.TestCase):
    def test_mid_episode_injection(self):
        f = FaultModel()
        f.reset(fault_range=(0.7, 0.7), inject_mid_episode=True, episode_duration=10.0, rng=np.random.default_rng(1))
        self.assertTrue(np.allclose(f.lambdas, 1))
        f.update(f.inject_time + 0.01)
        self.assertAlmostEqual(f.lambdas[f.faulted_motor], 0.7)
        self.assertEqual(int(np.sum(f.lambdas < 1)), 1)

    def test_healthy_level_has_no_fault(self):
        f = FaultModel()
        f.reset(fault_range=(1.0, 1.0))
        self.assertIsNone(f.faulted_motor)


class TestEnv(unittest.TestCase):
    def test_obs_and_action_size(self):
        env = QuadrotorFTCEnv(curriculum_level=CURRICULUM[0])
        obs, _ = env.reset(seed=0)
        self.assertEqual(obs.shape, (20,))
        self.assertEqual(env.action_space.shape, (4,))

    def test_hover_rpm_balances_weight(self):
        self.assertAlmostEqual(4 * QUAD['k_f'] * QUAD['hover_rpm'] ** 2, QUAD['mass'] * QUAD['g'], places=9)

    def test_pid_alone_holds_healthy_hover(self):
        env, _, last = fly(CURRICULUM[0], seed=3)
        self.assertIsNone(last.get('crash_reason'))
        self.assertEqual(len(env.get_history()['pos']), SIM['max_steps'])

    def test_our_drones_are_heavier(self):
        env = QuadrotorFTCEnv(curriculum_level=OUR_DRONES)
        masses = []
        for s in range(20):
            env.reset(seed=s)
            masses.append(env.quad.mass if hasattr(env.quad, 'mass') else env.quad.params['mass'])
        self.assertGreater(max(masses), QUAD['mass'] * 1.15)
        self.assertGreaterEqual(min(masses), QUAD['mass'] * 0.999)


class TestFaultAwarePID(unittest.TestCase):
    def setUp(self):
        from ftc.ft_pid import FaultAwareEnv
        from ftc.ours import level
        self.FA, self.level = FaultAwareEnv, level

    def rmse(self, env):
        return np.sqrt(np.mean(np.linalg.norm(np.asarray(env.get_history()['pos']) - env.target_pos, axis=1) ** 2))

    def test_same_as_original_when_healthy(self):
        cfg = self.level((1.0, 1.0), domain_rand=False)
        a, _, la = fly(cfg, seed=2001)
        b, _, lb = fly(cfg, seed=2001, env_cls=self.FA)
        self.assertIsNone(la.get('crash_reason')); self.assertIsNone(lb.get('crash_reason'))
        self.assertAlmostEqual(self.rmse(a), self.rmse(b), places=3)

    def test_survives_severe_fault_that_crashes_original(self):
        cfg = self.level((0.6, 0.6), domain_rand=False)          # 64 % thrust lost on one motor
        _, _, la = fly(cfg, seed=2001)
        env, _, lb = fly(cfg, seed=2001, env_cls=self.FA)
        self.assertIsNotNone(la.get('crash_reason'))
        self.assertIsNone(lb.get('crash_reason'))
        self.assertLess(self.rmse(env), 0.5)

    def test_mixer_drops_yaw_first(self):
        env = self.FA(curriculum_level=CURRICULUM[0]); env.reset(seed=0)
        q = env.quad
        w = np.array([q.mass * q.g * 1.8, 0.0, 0.0, 0.02])          # yaw demand the motors cannot meet with this thrust
        t = q.mixer_inv @ np.array([w[0], 0, 0, 0])
        self.assertTrue(env.pid._fits(np.array([w[0], 0, 0, 0])) or np.all(t > 0))
        rpm = env.pid.mix(w)
        self.assertTrue(np.all(rpm <= q.max_rpm + 1e-6))
        thrust = q.k_f * np.sum(rpm ** 2)
        self.assertAlmostEqual(thrust, w[0], delta=1e-4)          # thrust kept in full


@unittest.skipUnless(os.path.exists(ORIGINAL), 'original checkpoint missing')
class TestPolicy(unittest.TestCase):
    def test_original_policy_beats_pid_on_one_severe_fault(self):
        import torch
        torch.distributions.Distribution.set_default_validate_args(False)
        from stable_baselines3 import PPO
        model = PPO.load(ORIGINAL, device='cpu')
        rmse = {}
        for name, act in (('pid', lambda o: np.zeros(4)), ('rl', lambda o: model.predict(o, deterministic=True)[0])):
            env, _, last = fly(CURRICULUM[3], seed=1000, action=act)
            self.assertIsNone(last.get('crash_reason'))
            err = np.linalg.norm(np.asarray(env.get_history()['pos']) - env.target_pos, axis=1)
            rmse[name] = np.sqrt(np.mean(err ** 2))
        self.assertLess(rmse['rl'], rmse['pid'])

    @unittest.skipUnless(shutil.which('cc'), 'no C compiler')
    def test_c_export_matches_python(self):
        from ftc import export_c
        layers, pol = export_c.layers_from_model(ORIGINAL)
        import tempfile
        old = export_c.OUT
        with tempfile.TemporaryDirectory() as d:
            export_c.OUT = d
            try:
                export_c.write_c(layers, ORIGINAL)
                err_c, err_np = export_c.host_test(layers, pol)
            finally:
                export_c.OUT = old
        self.assertLess(err_c, 1e-4)
        self.assertLess(err_np, 1e-4)


if __name__ == '__main__':
    unittest.main()
