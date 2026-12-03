"""Every controller on the same drones and faults.

    python -m ftc.compare                    # about 5 min on 6 cores

Controllers
    pid       : the original cascaded PID alone
    original  : PID + the original RL model (the author's checkpoint)
    retrained : PID + RL fine-tuned for our drones
    fa_pid    : the fault-aware PID alone (ftc/ft_pid.py: yaw-aware tilt, yaw-last mixer)
    fa_rl     : fault-aware PID + RL fine-tuned on top of it

Same metric as the original eval.py: crash = episode ended early (tilt, position error or ground),
RMSE = root mean square of the 3D position error over the whole 10 s episode (survivors only).
Every controller sees exactly the same drones and faults (same seeds).

Conditions
    original : the original paper's test (bare 27 g drone, lambda 0.65 to 0.85, 100 episodes)
    ours     : our drones (27 to 36 g, inertia and thrust spread, lambda 0.6 to 0.85, 100 episodes)
    sweep    : our drones, fixed lambda from 1.0 to 0.5, 30 episodes each

Writes docs/figures/ftc_compare.json, ftc_sweep.png and ftc_example.png.
"""
import json
import os
from multiprocessing import Pool

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FIG = os.path.join(ROOT, 'docs', 'figures')
MODELS = {'original': os.path.join(ROOT, 'ftc', 'original', 'level_3_severe_fault.zip'),
          'retrained': os.path.join(ROOT, 'ftc', 'models', 'ours_final.zip'),
          'fa_rl': os.path.join(ROOT, 'ftc', 'models', 'fa_final.zip')}
SWEEP = [1.0, 0.9, 0.8, 0.75, 0.7, 0.65, 0.6, 0.55, 0.5]


def make_env(ctl, cfg):
    if ctl.startswith('fa'):
        from ftc.ft_pid import FaultAwareEnv
        return FaultAwareEnv(curriculum_level=cfg)
    from ftc.env import QuadrotorFTCEnv
    return QuadrotorFTCEnv(curriculum_level=cfg)


def uses_rl(ctl):
    return ctl not in ('pid', 'fa_pid')
_cache = {}


def _model(name):
    if name not in _cache:
        import torch
        torch.distributions.Distribution.set_default_validate_args(False)
        from stable_baselines3 import PPO
        _cache[name] = PPO.load(MODELS[name], device='cpu')
    return _cache[name]


def episode(job):
    ctl, cfg, seed, record = job
    env = make_env(ctl, cfg)
    obs, info = env.reset(seed=seed)
    model = _model(ctl) if uses_rl(ctl) else None
    done = trunc = False
    while not (done or trunc):
        a = np.zeros(4) if model is None else model.predict(obs, deterministic=True)[0]
        obs, _, done, trunc, last = env.step(a)
    h = env.get_history()
    err = np.linalg.norm(np.asarray(h['pos']) - env.target_pos, axis=1)
    out = {'ctl': ctl, 'seed': seed, 'crashed': last.get('crash_reason') is not None,
           'rmse': float(np.sqrt(np.mean(err ** 2))), 'lambda': float(info.get('fault_magnitude', 1.0)),
           'motor': None if info.get('faulted_motor') is None else int(info['faulted_motor']) + 1}
    if record:
        out['t'] = list(map(float, h['time'])); out['z'] = [float(p[2]) for p in h['pos']]
        out['err'] = list(map(float, err)); out['inject'] = float(env.fault.inject_time)
    return out


def stats(rows):
    surv = [r['rmse'] for r in rows if not r['crashed']]
    return {'n': len(rows), 'crash_rate': sum(r['crashed'] for r in rows) / len(rows),
            'rmse_mean': float(np.mean(surv)) if surv else None, 'rmse_std': float(np.std(surv)) if surv else None}


def main():
    from ftc.ours import ORIGINAL_TEST, level
    ctls = [c for c in ('pid', 'original', 'retrained', 'fa_pid', 'fa_rl') if not uses_rl(c) or os.path.exists(MODELS[c])]
    conds = {'original': (ORIGINAL_TEST, 100), 'ours': (level((0.6, 0.85)), 100)}
    jobs, keys = [], []
    for cname, (cfg, n) in conds.items():
        for c in ctls:
            for i in range(n):
                jobs.append((c, cfg, 1000 + i, False)); keys.append((cname, c))
    for lam in SWEEP:
        cfg = level((lam, lam)) if lam < 1 else level((1.0, 1.0))
        for c in ctls:
            for i in range(30):
                jobs.append((c, cfg, 2000 + i, False)); keys.append((f'sweep_{lam}', c))
    with Pool(6) as pool:
        rows = pool.map(episode, jobs, chunksize=4)
    res = {}
    for (cname, c), r in zip(keys, rows):
        res.setdefault(cname, {}).setdefault(c, []).append(r)
    summary = {k: {c: stats(v) for c, v in d.items()} for k, d in res.items()}

    print(f"{'condition':>16} | " + ' | '.join(f'{c:>18}' for c in ctls))
    for k in ['original', 'ours'] + [f'sweep_{l}' for l in SWEEP]:
        cells = []
        for c in ctls:
            s = summary[k][c]
            cells.append(f"{100 * s['crash_rate']:4.0f}% crash {s['rmse_mean'] * 100 if s['rmse_mean'] else float('nan'):5.1f} cm")
        print(f'{k:>16} | ' + ' | '.join(f'{x:>18}' for x in cells))
    os.makedirs(FIG, exist_ok=True)
    json.dump(summary, open(os.path.join(FIG, 'ftc_compare.json'), 'w'), indent=1)

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from scripts import analyze_run
    analyze_run.style(plt)
    col = {'pid': '#c8551b', 'original': '#e3a27a', 'retrained': '#8a8f99', 'fa_pid': '#5b8fd1', 'fa_rl': '#123f7a'}
    lab = {'pid': 'PID only', 'original': 'PID + RL (original model)', 'retrained': 'PID + RL (retrained)',
           'fa_pid': 'fault-aware PID only', 'fa_rl': 'fault-aware PID + RL'}
    sty = {'pid': 'o-', 'original': 's--', 'retrained': 'd--', 'fa_pid': 'o-', 'fa_rl': '^-'}
    loss = [100 * (1 - l ** 2) for l in SWEEP]          # lambda scales RPM, thrust goes with RPM^2
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.0))
    for c in ctls:
        ss = [summary[f'sweep_{l}'][c] for l in SWEEP]
        ax[0].plot(loss, [100 * (1 - s['crash_rate']) for s in ss], sty[c], color=col[c], label=lab[c], ms=5)
        ax[1].plot(loss, [100 * s['rmse_mean'] if s['rmse_mean'] else np.nan for s in ss], sty[c], color=col[c], label=lab[c], ms=5)
    ax[0].set_xlabel('thrust lost on one motor [%]'); ax[0].set_ylabel('flights survived [%]'); ax[0].set_ylim(-5, 105)
    ax[1].set_xlabel('thrust lost on one motor [%]'); ax[1].set_ylabel('position RMSE [cm]')
    ax[0].set_title('Survival, our drones (30 flights per point)'); ax[1].set_title('Hover accuracy of survivors')
    ax[0].legend(fontsize=8, loc='lower left')
    fig.tight_layout(); fig.savefig(os.path.join(FIG, 'ftc_sweep.png'), dpi=160); plt.close(fig)

    cfg = level((0.62, 0.62))
    fig, ax = plt.subplots(figsize=(10.5, 3.4))
    for c in ctls:
        r = episode((c, cfg, 7, True))
        ax.plot(r['t'], r['err'], color=col[c], label=lab[c] + (' (crashed)' if r['crashed'] else ''))
    ax.axvline(r['inject'], ls=':', color='#555')
    ax.text(r['inject'] + 2.6, ax.get_ylim()[1] * 0.85, f"M{r['motor']} at 62 % RPM (62 % thrust lost)", fontsize=9, color='#555')
    ax.set_xlabel('time [s]'); ax.set_ylabel('position error [m]'); ax.legend(fontsize=8, loc='upper left')
    fig.tight_layout(); fig.savefig(os.path.join(FIG, 'ftc_example.png'), dpi=160); plt.close(fig)
    print('saved docs/figures/ftc_compare.json, ftc_sweep.png, ftc_example.png')


if __name__ == '__main__':
    main()
