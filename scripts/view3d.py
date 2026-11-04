"""3D view of the formation flight: the 6 x 6 x 6 m cage, the geofence, the 4
Lighthouse base stations with their fields of view, the drones with trails,
their setpoints and target slots, and the closest-pair distance over time.

Live simulation (runs the real ground-station code on the simulator, real time):
    python -m scripts.view3d --sim
    python -m scripts.view3d --sim --sequence cross             # CBF stress test
    python -m scripts.view3d --sim --sequence cross --no-cbf    # same without the CBF
    python -m scripts.view3d --sim --inject lighthouse:cf2@20   # failure injection
    python -m scripts.view3d --sim --speed 2                    # twice real time

Replay of any logged run (simulator now, real flights later):
    python -m scripts.view3d --replay logs/<stamp>_show_sim_cbf_summary.json
    python -m scripts.view3d --replay <summary.json> --speed 4
    python -m scripts.view3d --replay <summary.json> --save docs/figures/show_3d.gif

In the window: drag to rotate, scroll or right-drag to zoom, close it to stop.
Live runs also write their normal logs to logs/, so they can be replayed later.
"""
import argparse
import collections
import os
import sys
import threading

import numpy as np

from config import arena, lighthouse
from gcs.safety import ellipsoid_metric
from scripts import analyze_run

INK, INK_2, GRID = analyze_run.INK, analyze_run.INK_2, '#c9cdd2'
FIX_COLOR = {'good': '#2a78d6', 'weak': '#7fb0e6', 'single': '#eda100', 'none': '#b9481a'}
TRAIL_S = 3.0          # seconds of trail behind each drone


def box_edges(lo, hi):
    (x0, y0, z0), (x1, y1, z1) = lo, hi
    c = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0), (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    idx = [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)]
    return [(c[a], c[b]) for a, b in idx]


def min_pair(pos):
    air = [p for p in pos.values() if p is not None and p[2] > 0.05]
    best = None
    for i in range(len(air)):
        for j in range(i + 1, len(air)):
            m = ellipsoid_metric(air[i], air[j])
            best = m if best is None else min(best, m)
    return best


class Scene:
    """All drawing. update(frame) takes one frame dict:
    t, step, phase, pos {name: xyz}, sp {name: xyz} or None, goal {name: xyz or None} or None,
    fix {name: level} or None, nbs {name: int} or None, events [str], outcome str or None."""

    def __init__(self, fig, names, title):
        import matplotlib.pyplot as plt
        self.plt = plt
        self.names = names
        gs = fig.add_gridspec(2, 2, width_ratios=[2.1, 1], height_ratios=[1, 1.15], wspace=0.08, hspace=0.3)
        self.ax = fig.add_subplot(gs[:, 0], projection='3d')
        self.ax2 = fig.add_subplot(gs[0, 1])
        self.ax3 = fig.add_subplot(gs[1, 1])
        self.ax3.axis('off')
        fig.suptitle(title, fontsize=12)
        self._static()
        self.trails = {n: collections.deque(maxlen=int(TRAIL_S / 0.05)) for n in names}
        self.hist_t, self.hist_m = [], []
        ax = self.ax
        self.art = {}
        for i, n in enumerate(names):
            c = analyze_run.SERIES[i % len(analyze_run.SERIES)]
            self.art[n] = {
                'dot': ax.plot([], [], [], 'o', color=c, ms=9, mec='white', mew=0.8, label=n)[0],
                'trail': ax.plot([], [], [], '-', color=c, lw=1.4, alpha=0.6)[0],
                'shadow': ax.plot([], [], [], ':', color=c, lw=1, alpha=0.5)[0],
                'sp': ax.plot([], [], [], 'x', color=c, ms=6, mew=1.2)[0],
                'goal': ax.plot([], [], [], 'o', mfc='none', mec=c, ms=12, mew=1.4)[0],
                'label': ax.text(0, 0, 0, '', fontsize=8, color=INK_2),
            }
        ax.legend(loc='upper left', ncol=len(names), fontsize=8, frameon=False)
        self.line_m, = self.ax2.plot([], [], color=analyze_run.SERIES[0], lw=1.8)
        self.ax2.axhline(1.0, color=INK, lw=1, ls=':')
        self.ax2.text(0.99, 1.0, 'keep-out ', transform=self.ax2.get_yaxis_transform(), ha='right', va='bottom',
                      fontsize=8, color=INK_2)
        self.ax2.set(ylim=(0, 6), xlabel='time [s]', ylabel='closest pair (ellipsoid)')
        self.ax2.set_title('Closest pair over time', fontsize=10)
        self.info = self.ax3.text(0.0, 1.0, '', va='top', ha='left', family='monospace', fontsize=9,
                                  transform=self.ax3.transAxes, color=INK)

    def _static(self):
        ax = self.ax
        L = 3.0
        for a, b in box_edges((-L, -L, 0), (L, L, 6.0)):                       # the cage
            ax.plot(*zip(a, b), color=GRID, lw=1)
        for a, b in box_edges(arena.fence_min()[:2] + (0.0,), arena.fence_max()):   # the geofence
            ax.plot(*zip(a, b), color=analyze_run.SERIES[1], lw=0.9, ls='--', alpha=0.7)
        for v in np.arange(-3, 3.01, 1.0):                                        # floor grid
            ax.plot([v, v], [-L, L], [0, 0], color=GRID, lw=0.5, alpha=0.6)
            ax.plot([-L, L], [v, v], [0, 0], color=GRID, lw=0.5, alpha=0.6)
        c = lighthouse.COVERAGE
        for bs in lighthouse.configured():                                        # base stations + FOV
            t = np.array(bs['position'], dtype=float)
            R = np.array(lighthouse.rotation_matrix(bs))
            ax.plot([t[0]], [t[1]], [t[2]], 's', color=INK, ms=7)
            ax.text(t[0], t[1], t[2] + 0.25, f"BS{bs['channel']}", fontsize=8, color=INK, ha='center')
            fwd = R @ np.array([1.0, 0, 0])
            ax.plot(*zip(t, t + 1.4 * fwd), color=INK, lw=1.2)
            for az in (-c['FOV_H'] / 2, c['FOV_H'] / 2):
                for el in (-c['FOV_V'] / 2, c['FOV_V'] / 2):
                    v = np.array([1.0, np.tan(np.radians(az)), np.tan(np.radians(el))])
                    d = R @ (v / np.linalg.norm(v))
                    ax.plot(*zip(t, t + 1.0 * d), color=INK_2, lw=0.6, alpha=0.5)
        ax.set(xlim=(-3, 3), ylim=(-3, 3), zlim=(0, 6), xlabel='x [m]', ylabel='y [m]', zlabel='z [m]')
        ax.set_box_aspect((1, 1, 1))
        ax.view_init(elev=24, azim=-58)
        for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
            axis.pane.set_alpha(0.0)

    def update(self, f):
        for n in self.names:
            a = self.art[n]
            p = f['pos'].get(n)
            if p is None:
                continue
            x, y, z = p
            self.trails[n].append(p)
            tr = np.array(self.trails[n])
            a['dot'].set_data_3d([x], [y], [z])
            a['trail'].set_data_3d(tr[:, 0], tr[:, 1], tr[:, 2])
            a['shadow'].set_data_3d([x, x], [y, y], [0, z])
            sp = (f.get('sp') or {}).get(n)
            a['sp'].set_data_3d(*(([sp[0]], [sp[1]], [sp[2]]) if sp is not None else ([], [], [])))
            g = (f.get('goal') or {}).get(n)
            a['goal'].set_data_3d(*(([g[0]], [g[1]], [g[2]]) if g is not None else ([], [], [])))
            a['label'].set_position((x, y))
            a['label'].set_3d_properties(z + 0.18, None)
            a['label'].set_text(n)
        m = min_pair(f['pos'])
        if m is not None:
            self.hist_t.append(f['t'])
            self.hist_m.append(min(m, 6.0))
            self.line_m.set_data(self.hist_t, self.hist_m)
            self.ax2.set_xlim(0, max(10.0, f['t'] * 1.05))
        lines = [f"t      {f['t']:6.1f} s", f"phase  {f['phase']}", f"step   {f['step']}",
                 f"closest pair  {'on ground' if m is None else f'{m:.2f}'}" + ('   INSIDE KEEP-OUT' if m is not None and m < 1 else ''),
                 '']
        fix, nbs = f.get('fix'), f.get('nbs')
        if fix or nbs:
            lines.append('Lighthouse fix per drone')
            for n in self.names:
                lv = (fix or {}).get(n, '')
                k = (nbs or {}).get(n)
                lines.append(f"  {n}  {lv:<7} {'' if k is None else f'{k} base stations'}")
            lines.append('')
        if f.get('events'):
            lines.append('Safety events')
            for e in f['events'][-3:]:
                lines += ['  ' + e[i:i + 44] for i in range(0, min(len(e), 132), 44)]
            lines.append('')
        if f.get('outcome'):
            o = 'Outcome: ' + f['outcome']
            lines += [o[i:i + 46] for i in range(0, min(len(o), 138), 46)]
        self.info.set_text('\n'.join(lines))


# ---- sources -------------------------------------------------------------------------------
class LiveSource:
    """Runs the mission on the simulator in a background thread, real time."""

    def __init__(self, args):
        from gcs import faults
        from gcs.mission import Mission, build_sequence
        from sim.sim_swarm import SimSwarm
        self.names = ['cf1', 'cf2', 'cf3', 'cf4'][:args.drones]
        self.sim = SimSwarm(names=self.names, realtime=True, seed=args.seed)
        self.sim_speed = args.speed
        if args.speed != 1.0:
            self._scale_time(args.speed)
        fl = [faults.parse(x) for x in args.inject]
        tag = f"{args.sequence}_sim_{'baseline' if args.no_cbf else 'cbf'}"
        self.mission = Mission(self.sim, self.names, use_cbf=not args.no_cbf, tag=tag, faults=fl, out=print)
        self.steps = build_sequence(args.sequence, len(self.names), args.hold)
        self.summary = None
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.title = (f"Simulation (live): {args.sequence}, CBF {'off' if args.no_cbf else 'on'}"
                      + (f", faults {' '.join(args.inject)}" if args.inject else '')
                      + ('' if args.speed == 1 else f', {args.speed:g}x speed'))

    def _scale_time(self, speed):
        import time as _t
        sim = self.sim
        orig_wait = sim.wait

        def wait(seconds):              # same physics, wall clock runs `speed` times faster
            end = sim.t + max(0.0, seconds)
            wall0, sim0 = _t.monotonic(), sim.t
            while sim.t < end - 1e-9:
                sim._step(min(0.01, end - sim.t))
                lag = (sim.t - sim0) / speed - (_t.monotonic() - wall0)
                if lag > 0:
                    _t.sleep(lag)
        sim.wait = wait
        self._orig_wait = orig_wait

    def _run(self):
        try:
            self.summary = self.mission.run(self.steps)
        except Exception as e:
            self.summary = {'outcome': f'error: {e}'}

    def start(self):
        self.thread.start()

    def frame(self):
        m, sim = self.mission, self.sim
        pos = {n: tuple(sim.all[n].p) for n in self.names}
        sp = {n: tuple(m.sp_sent[i]) for i, n in enumerate(m.names)} if m.sp_sent is not None and m.names else None
        goal = ({n: tuple(m.now_goals[i]) for i, n in enumerate(m.names)}
                if m.now_goals is not None and m.names else None)
        fix = {n: sim.all[n].est_err.level for n in self.names}
        nbs = {n: sim.all[n].est_err.n_bs for n in self.names}
        events = [f"{e['t']:.1f} s {e.get('kind', e['event'])}: {e.get('detail', e.get('reason', ''))}"
                  for e in m.stats['events']]
        return {'t': sim.t, 'phase': m.now_phase, 'step': m.now_step, 'pos': pos, 'sp': sp, 'goal': goal,
                'fix': fix, 'nbs': nbs, 'events': events,
                'outcome': self.summary['outcome'] if self.summary else None}


class ReplaySource:
    """Plays back a logged run (true positions for simulator runs, estimates for real ones)."""

    def __init__(self, summary_path):
        import json
        from scripts.sim_reference import replay_data
        s = json.load(open(summary_path))
        self.data = replay_data(s, os.path.basename(summary_path), stride=1)
        self.names = self.data['drones']
        fr = self.data['frames']
        self.n = len(fr['t'])
        self.title = (f"Replay: {os.path.basename(summary_path).replace('_summary.json', '')}  "
                      f"({'simulator, true positions' if not s['real'] else 'real flight, onboard estimates'})")
        self.outcome = s['outcome']

    def frame(self, k):
        fr = self.data['frames']
        k = min(k, self.n - 1)
        t = fr['t'][k]
        events = [f"{e['t']:.1f} s {e['detail']}" for e in self.data['events']
                  if e['event'] in ('safety', 'land_all') and e['t'] <= t]
        return {'t': t, 'phase': fr['phase'][k], 'step': fr['step'][k],
                'pos': {n: tuple(fr['pos'][n][k]) for n in self.names},
                'goal': {n: (tuple(fr['goal'][n][k]) if fr['goal'][n][k] else None) for n in self.names},
                'nbs': ({n: fr['nbs'][n][k] for n in self.names} if 'nbs' in fr else None),
                'events': events, 'outcome': self.outcome if k == self.n - 1 else None}


# ---- main ----------------------------------------------------------------------------------
def main():
    from gcs.mission import SEQUENCES
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument('--sim', action='store_true', help='run the simulator live and watch it in 3D')
    mode.add_argument('--replay', metavar='SUMMARY_JSON', help='replay a logged run in 3D')
    ap.add_argument('--sequence', default='show', choices=SEQUENCES)
    ap.add_argument('--no-cbf', action='store_true', help='baseline: no CBF safety filter')
    ap.add_argument('--hold', type=float, default=None, help='hold per shape [s]')
    ap.add_argument('--inject', nargs='*', default=[], help='faults KIND:DRONE@SECONDS')
    ap.add_argument('--drones', type=int, default=4, choices=[1, 2, 3, 4])
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--speed', type=float, default=1.0, help='playback speed (live: faster than real time)')
    ap.add_argument('--save', default=None, help='replay only: save a GIF instead of opening a window')
    args = ap.parse_args()

    import matplotlib
    if args.save:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter
    analyze_run.style(plt)
    plt.rcParams['axes.grid'] = False

    if args.sim:
        if args.save:
            sys.exit('--save works with --replay (record a live run first, then replay it with --save).')
        src = LiveSource(args)
        fig = plt.figure(figsize=(14, 8))
        scene = Scene(fig, src.names, src.title)
        src.start()
        anim = FuncAnimation(fig, lambda _: scene.update(src.frame()), interval=60, cache_frame_data=False)
        plt.show()
        return anim

    src = ReplaySource(args.replay)
    fig = plt.figure(figsize=(14, 8))
    scene = Scene(fig, src.names, src.title)
    if args.save:
        step = max(1, round(2 * args.speed))                 # frames are 50 ms apart; GIF at 10 fps
        ks = list(range(0, src.n, step)) + [src.n - 1]
        anim = FuncAnimation(fig, lambda i: scene.update(src.frame(ks[i])), frames=len(ks), cache_frame_data=False)
        anim.save(args.save, writer=PillowWriter(fps=10), dpi=70)
        print(f'Saved {args.save} ({len(ks)} frames)')
        return anim
    counter = {'k': 0}

    def tick(_):
        scene.update(src.frame(counter['k']))
        counter['k'] = min(counter['k'] + max(1, round(args.speed)), src.n - 1)
    anim = FuncAnimation(fig, tick, interval=50, cache_frame_data=False)
    plt.show()
    return anim


if __name__ == '__main__':
    main()
