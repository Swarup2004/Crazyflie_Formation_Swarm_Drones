"""Side-by-side video: the original PID vs our fault-tolerant controller, same drone, same fault.

    python -m ftc.video                      # writes docs/videos/ftc_pid_vs_rl.mp4

Our controller is the fault-aware PID + RL (ftc/ft_pid.py plus ftc/models/fa_final.zip), or the
fault-aware PID alone if that model is not trained yet. Picks a severe fault on one of our
(heavier) drones where the original PID loses the drone and ours keeps it, from a fixed list of
seeds, so the video is reproducible.
The faulty motor's arm is drawn red from the moment the fault hits.
"""
import os

import numpy as np

from ftc.compare import MODELS, _model, make_env, uses_rl
from ftc.dynamics import euler_to_quat, quat_to_rotation_matrix
from ftc.ours import level

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, 'docs', 'videos', 'ftc_pid_vs_rl.mp4')
L = 0.12                                   # drawn arm length (scaled up from 4 cm so it is visible)
ARMS = np.array([[-1, 1, 0], [-1, -1, 0], [1, -1, 0], [1, 1, 0]]) * L / np.sqrt(2)   # M1..M4 (mixer layout)


def record(ctl, cfg, seed):
    env = make_env(ctl, cfg)
    obs, info = env.reset(seed=seed)
    model = _model(ctl) if uses_rl(ctl) else None
    done = trunc = False
    while not (done or trunc):
        a = np.zeros(4) if model is None else model.predict(obs, deterministic=True)[0]
        obs, _, done, trunc, last = env.step(a)
    h = env.get_history()
    return {'pos': np.asarray(h['pos']), 'euler': np.asarray(h['euler']), 't': np.asarray(h['time']),
            'crashed': last.get('crash_reason') is not None, 'motor': info.get('faulted_motor'),
            'lam': info.get('fault_magnitude', 1.0), 'inject': env.fault.inject_time, 'target': env.target_pos.copy(),
            'mass': env.quad.mass}


def pick(rl):
    """First seed where PID alone crashes and the RL controller survives."""
    cfg = level((0.62, 0.7))
    for seed in range(3000, 3200):
        p = record('pid', cfg, seed)
        if not p['crashed']:
            continue
        r = record(rl, cfg, seed)
        after = r['t'] >= r['inject']
        if not r['crashed'] and np.linalg.norm(r['pos'][after] - r['target'], axis=1).max() < 0.35:
            return p, r
    raise SystemExit('no seed found where PID crashes and RL holds within 35 cm')


def main():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import imageio_ffmpeg
    from matplotlib.animation import FFMpegWriter, FuncAnimation
    plt.rcParams['animation.ffmpeg_path'] = imageio_ffmpeg.get_ffmpeg_exe()
    rl = 'fa_rl' if os.path.exists(MODELS['fa_rl']) else 'fa_pid'
    pid, rlr = pick(rl)
    runs = [('Original PID', pid, '#c8551b'),
            ('Fault-aware PID + RL' if rl == 'fa_rl' else 'Fault-aware PID', rlr, '#1f5fae')]
    n = max(len(pid['t']), len(rlr['t']))
    fig = plt.figure(figsize=(16, 6.4), facecolor='#fafafa')
    gs = fig.add_gridspec(1, 3, width_ratios=[1, 1, 1.0], wspace=0.3, left=0.0, right=0.975, top=0.88, bottom=0.12)
    axes = [fig.add_subplot(gs[0, i], projection='3d') for i in range(2)]
    axe = fig.add_subplot(gs[0, 2])
    lost = 100 * (1 - pid['lam'] ** 2)
    fig.suptitle(f"Motor M{pid['motor'] + 1} drops to {100 * pid['lam']:.0f} % RPM ({lost:.0f} % thrust lost) at "
                 f"t = {pid['inject']:.1f} s.  Drone mass {1000 * pid['mass']:.0f} g.  Simulation.", fontsize=13)
    for ax, (name, r, c) in zip(axes, runs):
        ax.set_title(name, color=c, fontsize=13, pad=0)
    for (name, r, c) in runs:
        e = np.linalg.norm(r['pos'] - r['target'], axis=1)
        axe.plot(r['t'], e, color=c, lw=1.2, alpha=0.35)
    axe.axvline(pid['inject'], ls=':', color='#555'); axe.set_xlim(0, 10); axe.set_ylim(0, 1.0)
    axe.set_xlabel('time [s]'); axe.set_ylabel('distance from hover point [m]'); axe.grid(alpha=0.3)
    cursors = [axe.plot([], [], 'o', color=c, ms=7)[0] for _, _, c in runs]
    live = [axe.plot([], [], color=c, lw=2.2, label=name)[0] for name, _, c in runs]
    axe.legend(loc='upper left', fontsize=10)
    info = axe.text(0.98, 0.62, '', transform=axe.transAxes, ha='right', va='top', fontsize=11, family='monospace')

    def draw(k):
        for ax, (name, r, c) in zip(axes, runs):
            ax.cla()
            ax.set_xlim(-0.8, 0.8); ax.set_ylim(-0.8, 0.8); ax.set_zlim(0, 1.6)
            ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.set_zlabel('z [m]'); ax.view_init(18, -60)
            ax.set_title(name, color=c, fontsize=13)
            i = min(k, len(r['t']) - 1)
            ax.plot(*r['target'], marker='+', color='#333', ms=14, mew=2)
            ax.plot(r['pos'][:i + 1, 0], r['pos'][:i + 1, 1], r['pos'][:i + 1, 2], color=c, lw=1, alpha=0.6)
            Rm = quat_to_rotation_matrix(euler_to_quat(r['euler'][i]))
            p = r['pos'][i]
            fault_on = r['t'][i] >= r['inject'] and r['motor'] is not None
            for m in range(4):
                tip = p + Rm @ ARMS[m]
                bad = fault_on and m == r['motor']
                ax.plot([p[0], tip[0]], [p[1], tip[1]], [p[2], tip[2]], color='#d11' if bad else '#222', lw=3 if bad else 2)
                ax.plot([tip[0]], [tip[1]], [tip[2]], 'o', color='#d11' if bad else '#555', ms=6)
            ax.plot([p[0], p[0]], [p[1], p[1]], [0, p[2]], ls=':', color='#999', lw=0.8)
            if r['crashed'] and k >= len(r['t']) - 1:
                ax.text2D(0.5, 0.5, 'CRASHED', transform=ax.transAxes, ha='center', fontsize=26, color='#d11', weight='bold')
        lines = []
        for (name, r, c), cur, lv in zip(runs, cursors, live):
            i = min(k, len(r['t']) - 1)
            e = np.linalg.norm(r['pos'][:i + 1] - r['target'], axis=1)
            lv.set_data(r['t'][:i + 1], e); cur.set_data([r['t'][i]], [e[-1]])
            lines.append(f"{name.split(' ')[0]:>11}: {'crashed' if (r['crashed'] and k >= len(r['t']) - 1) else f'{e[-1] * 100:5.1f} cm'}")
        t = min(k, n - 1) * 0.02
        info.set_text(f"t = {t:4.1f} s\n" + '\n'.join(lines) + ('\nFAULT ACTIVE' if t >= pid['inject'] else ''))

    frames = list(range(0, n, 2)) + [n - 1] * 25                 # 50 Hz data at 25 fps = real time, 1 s hold
    anim = FuncAnimation(fig, lambda f: draw(f), frames=frames, cache_frame_data=False)
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    anim.save(OUT, writer=FFMpegWriter(fps=25, bitrate=4000, extra_args=['-pix_fmt', 'yuv420p']), dpi=100)
    plt.close(fig)
    print(f"wrote {os.path.relpath(OUT, ROOT)}  (PID crashed: {pid['crashed']}, RL crashed: {rlr['crashed']})")


if __name__ == '__main__':
    main()
