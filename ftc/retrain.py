"""Fine-tune the original PID+RL model for our drones (heavier, varied, harder faults).

    python -m ftc.retrain                    # 6 M steps from ftc/original, about 20 min on 8 cores
    python -m ftc.retrain --steps 2e6
    python -m ftc.retrain --base faultaware  # RL on top of the fault-aware PID (ftc/ft_pid.py), saves fa_final.zip

Starts from the user's trained checkpoint (ftc/original/level_3_severe_fault.zip), so it keeps
what was learned and adapts to the conditions in ftc/ours.py. Saves ftc/models/ours_final.zip,
checkpoints every 1 M steps, and ftc/models/ours_policy.npz (actor weights for a firmware port).
"""
import argparse
import os

import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import CheckpointCallback
from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor

from ftc.env import QuadrotorFTCEnv
from ftc.ft_pid import FaultAwareEnv
from ftc.ours import FA_DRONES, OUR_DRONES

torch.distributions.Distribution.set_default_validate_args(False)
HERE = os.path.dirname(os.path.abspath(__file__))
MODELS = os.path.join(HERE, 'models')
ORIGINAL = os.path.join(HERE, 'original', 'level_3_severe_fault.zip')


def make(rank, base='original'):
    def f():
        env = (FaultAwareEnv(curriculum_level=FA_DRONES) if base == 'faultaware'
               else QuadrotorFTCEnv(curriculum_level=OUR_DRONES))
        env.rng = np.random.default_rng(5000 + rank)
        return env
    return f


def export_actor(model, path):
    """Deterministic actor only: obs (20) -> tanh(256) -> tanh(256) -> 4, clipped to [-1, 1]."""
    pol = model.policy
    layers = [m for m in pol.mlp_extractor.policy_net if isinstance(m, torch.nn.Linear)] + [pol.action_net]
    np.savez(path, **{f'W{i}': l.weight.detach().cpu().numpy() for i, l in enumerate(layers)},
             **{f'b{i}': l.bias.detach().cpu().numpy() for i, l in enumerate(layers)})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--steps', type=float, default=6e6)
    ap.add_argument('--envs', type=int, default=8)
    ap.add_argument('--lr', type=float, default=1.5e-4)
    ap.add_argument('--base', choices=['original', 'faultaware'], default='original')
    ap.add_argument('--init', default=None, help='checkpoint to start from (default: ftc/original, '
                    'or ftc/models/ours_final.zip for --base faultaware)')
    args = ap.parse_args()
    fa = args.base == 'faultaware'
    init = args.init or (os.path.join(MODELS, 'ours_final.zip') if fa else ORIGINAL)
    prefix = 'fa' if fa else 'ours'
    os.makedirs(MODELS, exist_ok=True)
    torch.set_num_threads(2)
    venv = VecMonitor(SubprocVecEnv([make(i, args.base) for i in range(args.envs)]))
    model = PPO.load(init, env=venv, device='cpu', custom_objects={'learning_rate': args.lr})
    model.learning_rate = args.lr
    model._setup_lr_schedule()
    model.tensorboard_log = None
    ckpt = CheckpointCallback(save_freq=max(1, 1_000_000 // args.envs), save_path=os.path.join(MODELS, 'ckpt'),
                              name_prefix=prefix)
    model.learn(int(args.steps), callback=ckpt, reset_num_timesteps=True)
    model.save(os.path.join(MODELS, f'{prefix}_final'))
    export_actor(model, os.path.join(MODELS, f'{prefix}_policy.npz'))
    print('saved', os.path.join(MODELS, f'{prefix}_final.zip'))


if __name__ == '__main__':
    main()
