"""3D flight console: the 6 x 6 x 6 m cage, the geofence, the 4 Lighthouse base
stations with their fields of view, the drones with trails, setpoints and target
slots, the closest pair over time, and controls.

Live simulation (the real ground-station code on the simulator):
    python -m scripts.view3d --sim                       # you fly it: Take off, pick shapes, Land
    python -m scripts.view3d --sim --sequence show       # scripted show, press Start
    python -m scripts.view3d --sim --sequence cross --no-cbf

Replay of any logged run (simulator now, real flights later):
    python -m scripts.view3d --replay logs/<stamp>_show_sim_cbf_summary.json
    python -m scripts.view3d --replay <summary.json> --save docs/figures/show_3d.gif

Controls in the window:
    Play / Pause    live: freezes the simulation clock; replay: stops playback
    Timeline        drag to look back at any moment (live runs pause while you look)
    Speed           0.5x, 1x, 2x, 4x
    Take off / Start, Reset after landing
    Fly to          Line, Square, Diamond, Tetrahedron, Rotating square, Land (manual mode)
    CBF             switch the safety filter on or off, also in flight
    Inject on       pick a drone, then Link, Battery, Flyaway, Jump or Lighthouse
    Mouse           drag the 3D view to rotate, scroll to zoom
Live runs write their normal logs to logs/, so they can be replayed afterwards.
"""
import argparse
import os
import queue
import sys
import threading

import numpy as np

from config import arena, lighthouse
from gcs.safety import ellipsoid_metric
from scripts import analyze_run

INK, INK_2, GRID = analyze_run.INK, analyze_run.INK_2, '#c9cdd2'
TRAIL_FRAMES = 50          # frames of trail behind each drone (about 3 s live)
SHAPE_BUTTONS = [('Line', 'line'), ('Square', 'square'), ('Diamond', 'diamond'), ('Tetrahedron', 'tetrahedron'),
                 ('Rotating sq.', 'rotating_square'), ('Land', 'land')]
FAULT_BUTTONS = [('Link', 'link'), ('Battery', 'battery'), ('Flyaway', 'flyaway'), ('Jump', 'jump'),
                 ('Lighthouse', 'lighthouse')]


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


# ---- drawing --------------------------------------------------------------------------------
class Scene:
    """Draws frame k of a list of frames. A frame is a dict: t, step, phase, pos {name: xyz},
    sp, goal ({name: xyz} or None), fix, nbs, events [str], outcome, min (closest pair)."""

    def __init__(self, fig, names, title, controls=True):
        self.names = names
        top = 0.22 if controls else 0.04
        self.ax = fig.add_axes([0.0, top, 0.64, 0.96 - top], projection='3d')
        self.ax2 = fig.add_axes([0.69, 0.66 if controls else 0.56, 0.29, 0.25 if controls else 0.33])
        self.ax3 = fig.add_axes([0.68, top, 0.31, 0.38 if controls else 0.46])
        self.ax3.axis('off')
        self.title = fig.suptitle(title, fontsize=12)
        self._static()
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
        self.head = self.ax2.axvline(0, color=INK, lw=1)
        self.ax2.axhline(1.0, color=INK, lw=1, ls=':')
        self.ax2.text(0.99, 1.0, 'keep-out ', transform=self.ax2.get_yaxis_transform(), ha='right', va='bottom',
                      fontsize=8, color=INK_2)
        self.ax2.set(ylim=(0, 6), xlim=(0, 10), xlabel='time [s]', ylabel='closest pair')
        self.ax2.set_title('Closest pair (ellipsoid distance)', fontsize=10)
        self.info = self.ax3.text(0.0, 1.0, '', va='top', ha='left', family='monospace', fontsize=9,
                                  transform=self.ax3.transAxes, color=INK)

    def _static(self):
        ax = self.ax
        L = 3.0
        for a, b in box_edges((-L, -L, 0), (L, L, 6.0)):                            # the cage
            ax.plot(*zip(a, b), color=GRID, lw=1)
        for a, b in box_edges(arena.fence_min()[:2] + (0.0,), arena.fence_max()):    # the geofence
            ax.plot(*zip(a, b), color=analyze_run.SERIES[1], lw=0.9, ls='--', alpha=0.7)
        for v in np.arange(-3, 3.01, 1.0):                                         # floor grid
            ax.plot([v, v], [-L, L], [0, 0], color=GRID, lw=0.5, alpha=0.6)
            ax.plot([-L, L], [v, v], [0, 0], color=GRID, lw=0.5, alpha=0.6)
        c = lighthouse.COVERAGE
        for bs in lighthouse.configured():                                         # base stations + FOV
            t = np.array(bs['position'], dtype=float)
            R = np.array(lighthouse.rotation_matrix(bs))
            ax.plot([t[0]], [t[1]], [t[2]], 's', color=INK, ms=7)
            ax.text(t[0], t[1], t[2] + 0.25, f"BS{bs['channel']}", fontsize=8, color=INK, ha='center')
            ax.plot(*zip(t, t + 1.4 * (R @ np.array([1.0, 0, 0]))), color=INK, lw=1.2)
            for az in (-c['FOV_H'] / 2, c['FOV_H'] / 2):
                for el in (-c['FOV_V'] / 2, c['FOV_V'] / 2):
                    v = np.array([1.0, np.tan(np.radians(az)), np.tan(np.radians(el))])
                    ax.plot(*zip(t, t + R @ (v / np.linalg.norm(v))), color=INK_2, lw=0.6, alpha=0.5)
        ax.set(xlim=(-3, 3), ylim=(-3, 3), zlim=(0, 6), xlabel='x [m]', ylabel='y [m]', zlabel='z [m]')
        ax.set_box_aspect((1, 1, 1))
        ax.view_init(elev=24, azim=-58)
        for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
            axis.pane.set_alpha(0.0)

    def draw(self, frames, k, message='', playback=False):
        """playback=True: a saved video or GIF, so no 'looking back' note on earlier frames."""
        if not frames:
            self.info.set_text(message)
            return
        k = max(0, min(k, len(frames) - 1))
        f = frames[k]
        trail = frames[max(0, k - TRAIL_FRAMES):k + 1]
        for n in self.names:
            a = self.art[n]
            p = f['pos'].get(n)
            if p is None:
                continue
            x, y, z = p
            tr = np.array([fr['pos'][n] for fr in trail])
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
        ts = [fr['t'] for fr in frames[:k + 1]]
        ms = [6.0 if fr['min'] is None else min(fr['min'], 6.0) for fr in frames[:k + 1]]
        self.line_m.set_data(ts, ms)
        self.head.set_xdata([f['t'], f['t']])
        self.ax2.set_xlim(0, max(10.0, frames[-1]['t'] * 1.05))
        m = f['min']
        lines = [f"t      {f['t']:6.1f} s" + ('' if playback or k == len(frames) - 1 else f"   (looking back, latest {frames[-1]['t']:.1f} s)"),
                 f"phase  {f['phase']}", f"step   {f['step']}",
                 f"closest pair  {'on ground' if m is None else f'{m:.2f}'}"
                 + ('   INSIDE KEEP-OUT' if m is not None and m < 1 else ''), '']
        fix, nbs = f.get('fix'), f.get('nbs')
        if fix or nbs:
            lines.append('Lighthouse fix per drone')
            for n in self.names:
                k_bs = (nbs or {}).get(n)
                lines.append(f"  {n}  {(fix or {}).get(n, ''):<7} {'' if k_bs is None else f'{k_bs} base stations'}")
            lines.append('')
        if f.get('events'):
            lines.append('Safety events')
            for e in f['events'][-3:]:
                lines += ['  ' + e[i:i + 44] for i in range(0, min(len(e), 132), 44)]
            lines.append('')
        if f.get('outcome'):
            o = 'Outcome: ' + f['outcome']
            lines += [o[i:i + 46] for i in range(0, min(len(o), 138), 46)]
        if message:
            lines += ['', message]
        self.info.set_text('\n'.join(lines))


# ---- sources -------------------------------------------------------------------------------
class LiveSource:
    """The mission on the simulator, real time, in a background thread. Manual mode
    (no --sequence): the mission flies whatever shape the buttons ask for."""

    def __init__(self, args):
        from gcs import faults
        from gcs.mission import Mission, build_sequence
        from sim.sim_swarm import SimSwarm
        self.args = args
        self.names = ['cf1', 'cf2', 'cf3', 'cf4'][:args.drones]
        self.manual = args.sequence is None
        self.sim = SimSwarm(names=self.names, realtime=True, seed=args.seed)
        self.sim.speed = args.speed
        fl = [faults.parse(x) for x in args.inject]
        tag = f"{args.sequence or 'manual'}_sim_{'baseline' if args.no_cbf else 'cbf'}"
        self.mission = Mission(self.sim, self.names, use_cbf=not args.no_cbf, tag=tag, faults=fl, out=print)
        self.steps = self._commands() if self.manual else build_sequence(args.sequence, len(self.names), args.hold)
        self.queue = queue.Queue()
        self.summary = None
        self.started = False
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.title = (f"Simulation (live, {'manual' if self.manual else args.sequence})"
                      + (f", faults {' '.join(args.inject)}" if args.inject else ''))

    def _commands(self):
        from gcs.mission import Step, shape_step
        inf = float('inf')
        yield Step('hover', lambda names, refs: refs.copy(), False, inf)      # after takeoff: hold until told
        while True:
            cmd = self.queue.get()
            self.mission.interrupt.clear()
            if cmd == 'land':
                return
            yield shape_step(cmd, len(self.names), inf)

    def _run(self):
        try:
            self.summary = self.mission.run(self.steps)
        except Exception as e:
            self.summary = {'outcome': f'error: {e}'}

    def start(self):
        if not self.started:
            self.started = True
            self.thread.start()

    @property
    def flying(self):
        return self.started and self.summary is None and self.mission.flying and not self.mission.landing

    def command(self, cmd):
        """Shape name or 'land'. Returns a message for the info panel."""
        if not self.started:
            return 'Press Take off first.'
        if self.summary is not None or self.mission.landing:
            return 'Already landed. Press Reset to fly again.'
        if not self.manual:
            if cmd == 'land':
                self.mission.interrupt.set()
                self.queue.put(cmd)
                return 'Landing (scripted run stopped).'
            return 'Scripted run. Start with --sim and no --sequence to pick shapes yourself.'
        if cmd not in ('line', 'land') and len(self.names) != 4:
            return f'{cmd} needs 4 drones.'
        self.queue.put(cmd)
        self.mission.interrupt.set()
        return f"-> {cmd.replace('_', ' ')}"

    def frame(self):
        m, sim = self.mission, self.sim
        pos = {n: tuple(sim.all[n].p) for n in self.names}
        names = m.names or []
        sp = {n: tuple(m.sp_sent[i]) for i, n in enumerate(names)} if m.sp_sent is not None and names else None
        goal = {n: tuple(m.now_goals[i]) for i, n in enumerate(names)} if m.now_goals is not None and names else None
        events = [f"{e['t']:.1f} s {e.get('kind', e['event'])}: {e.get('detail', e.get('reason', ''))}"
                  for e in m.stats['events']]
        return {'t': sim.t, 'phase': m.now_phase if self.started else 'on the ground, press Take off',
                'step': m.now_step, 'pos': pos, 'sp': sp, 'goal': goal, 'min': min_pair(pos),
                'fix': {n: sim.all[n].est_err.level for n in self.names},
                'nbs': {n: sim.all[n].est_err.n_bs for n in self.names},
                'events': events, 'outcome': self.summary['outcome'] if self.summary else None}


def load_replay(summary_path):
    import json
    from scripts.sim_reference import replay_data
    s = json.load(open(summary_path))
    d = replay_data(s, os.path.basename(summary_path), stride=1)
    fr, names = d['frames'], d['drones']
    frames = []
    for k, t in enumerate(fr['t']):
        events = [f"{e['t']:.1f} s {e['detail']}" for e in d['events'] if e['event'] in ('safety', 'land_all') and e['t'] <= t]
        frames.append({'t': t, 'phase': fr['phase'][k], 'step': fr['step'][k],
                       'pos': {n: tuple(fr['pos'][n][k]) for n in names},
                       'goal': {n: (tuple(fr['goal'][n][k]) if fr['goal'][n][k] else None) for n in names},
                       'nbs': {n: fr['nbs'][n][k] for n in names} if 'nbs' in fr else None,
                       'min': fr['min'][k], 'events': events, 'outcome': None})
    frames[-1]['outcome'] = s['outcome']
    title = (f"Replay: {os.path.basename(summary_path).replace('_summary.json', '')}  "
             f"({'simulator, true positions' if not s['real'] else 'real flight, onboard estimates'})")
    return names, frames, title


# ---- the console ----------------------------------------------------------------------------
class Console:
    def __init__(self, fig, args, live=None, replay=None):
        from matplotlib.widgets import Button, CheckButtons, RadioButtons, Slider
        self.fig, self.args, self.live = fig, args, live
        self.frames = []
        self.k = 0
        self.follow = True               # live: show the newest frame
        self.playing = live is None      # replay starts playing
        self.speed = args.speed
        self.message = ''
        self._setting = False
        if live:
            names, title = live.names, live.title
        else:
            names, self.frames, title = replay
        self.scene = Scene(fig, names, title)
        self.w = []

        def button(rect, label, cb, color='#eef1f4'):
            b = Button(fig.add_axes(rect), label, color=color, hovercolor='#dfe6ee')
            b.label.set_fontsize(9)
            b.on_clicked(cb)
            self.w.append(b)
            return b

        self.play_btn = button([0.03, 0.125, 0.08, 0.05], 'Pause' if self.playing or live else 'Play', self.on_play)
        self.slider = Slider(fig.add_axes([0.17, 0.137, 0.47, 0.025]), 'Timeline', 0.0, 1.0, valinit=1.0 if live else 0.0)
        self.slider.label.set_fontsize(9)
        self.slider.valtext.set_fontsize(9)
        self.slider.on_changed(self.on_slider)
        self.w.append(self.slider)
        fig.text(0.70, 0.205, 'Speed', fontsize=9)
        speeds = ['0.5x', '1x', '2x', '4x']
        self.speed_radio = RadioButtons(fig.add_axes([0.70, 0.085, 0.06, 0.115], frameon=False), speeds,
                                        active=speeds.index(f'{args.speed:g}x') if f'{args.speed:g}x' in speeds else 1)
        self.speed_radio.on_clicked(self.on_speed)
        self.w.append(self.speed_radio)
        if live:
            self.start_btn = button([0.79, 0.125, 0.09, 0.05], 'Take off' if live.manual else 'Start',
                                    self.on_start, color='#d6e8fa')
            self.cbf = CheckButtons(fig.add_axes([0.89, 0.11, 0.09, 0.08], frameon=False), ['CBF on'],
                                    [not args.no_cbf])
            self.cbf.on_clicked(self.on_cbf)
            self.w.append(self.cbf)
            fig.text(0.03, 0.082, 'Fly to', fontsize=9, color=INK_2)
            for i, (label, cmd) in enumerate(SHAPE_BUTTONS):
                button([0.03 + i * 0.083, 0.02, 0.078, 0.05], label, lambda _e, c=cmd: self.on_command(c),
                       color='#fbe3d6' if cmd == 'land' else '#eef1f4')
            fig.text(0.56, 0.115, 'Inject on', fontsize=9, color=INK_2)
            self.drone_radio = RadioButtons(fig.add_axes([0.555, 0.005, 0.06, 0.105], frameon=False), live.names,
                                            active=min(1, len(live.names) - 1))
            self.w.append(self.drone_radio)
            fig.text(0.63, 0.082, 'Fault', fontsize=9, color=INK_2)
            for i, (label, kind) in enumerate(FAULT_BUTTONS):
                button([0.63 + i * 0.072, 0.02, 0.068, 0.05], label, lambda _e, kd=kind: self.on_fault(kd),
                       color='#f6efd9')
            self.message = ('Manual mode: Take off, then pick shapes.' if live.manual else 'Press Start to fly.')

    # ---- callbacks
    def on_play(self, _e):
        if self.live:
            sim = self.live.sim
            sim.paused = not sim.paused
            if not sim.paused:
                self.follow = True
            self.play_btn.label.set_text('Play' if sim.paused else 'Pause')
        else:
            self.playing = not self.playing
            if self.playing and self.k >= len(self.frames) - 1:
                self.k = 0
            self.play_btn.label.set_text('Pause' if self.playing else 'Play')

    def on_slider(self, val):
        if self._setting or not self.frames:
            return
        if self.live and not self.live.sim.paused:
            self.live.sim.paused = True
            self.play_btn.label.set_text('Play')
        self.follow = False
        self.k = int(round(val * (len(self.frames) - 1)))
        if not self.live:
            self.playing = False
            self.play_btn.label.set_text('Play')

    def on_speed(self, label):
        self.speed = float(label[:-1])
        if self.live:
            self.live.sim.speed = self.speed

    def on_start(self, _e):
        lv = self.live
        if not lv.started:
            lv.start()
            self.start_btn.label.set_text('Reset')
            self.message = 'Flying. Pick a shape.' if lv.manual else 'Scripted show running.'
        elif lv.summary is None:
            self.message = 'Land first, then Reset.'
        else:
            self.live = LiveSource(self.live.args)
            self.live.sim.speed = self.speed
            self.live.mission.use_cbf = self.cbf.get_status()[0]
            self.frames, self.k, self.follow = [], 0, True
            self.start_btn.label.set_text('Take off' if self.live.manual else 'Start')
            self.play_btn.label.set_text('Pause')
            self.message = 'Reset. Press Take off.' if self.live.manual else 'Reset. Press Start.'

    def on_cbf(self, _label):
        on = self.cbf.get_status()[0]
        self.live.mission.use_cbf = on
        self.message = f"CBF {'on' if on else 'OFF (baseline)'}"

    def on_command(self, cmd):
        self.message = self.live.command(cmd)

    def on_fault(self, kind):
        lv = self.live
        if not lv.flying:
            self.message = 'Faults can be injected only while flying.'
            return
        drone = self.drone_radio.value_selected
        lv.sim.inject(kind, drone, lv.sim.t)
        self.message = f'Injected {kind} on {drone} at {lv.sim.t:.1f} s'

    # ---- timer
    def tick(self, _i):
        if self.live:
            if not self.live.sim.paused:
                f = self.live.frame()
                if not self.frames or f['t'] > self.frames[-1]['t'] or f['outcome'] != self.frames[-1]['outcome']:
                    self.frames.append(f)
                elif self.frames:
                    self.frames[-1] = f          # on the ground before takeoff: keep the latest
                if self.follow:
                    self.k = len(self.frames) - 1
            elif not self.frames:
                self.frames.append(self.live.frame())
        elif self.playing:
            self.k = min(self.k + max(1, round(self.speed)), len(self.frames) - 1)
            if self.k == len(self.frames) - 1:
                self.playing = False
                self.play_btn.label.set_text('Play')
        if self.frames:
            self._setting = True
            self.slider.set_val(self.k / max(1, len(self.frames) - 1))
            self.slider.valtext.set_text(f"{self.frames[self.k]['t']:.1f} s")
            self._setting = False
        self.scene.draw(self.frames, self.k, self.message)


def main():
    from gcs.mission import SEQUENCES
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument('--sim', action='store_true', help='live simulation with controls')
    mode.add_argument('--replay', metavar='SUMMARY_JSON', help='replay a logged run')
    ap.add_argument('--sequence', default=None, choices=SEQUENCES,
                    help='scripted sequence; leave out to fly shapes yourself with the buttons')
    ap.add_argument('--no-cbf', action='store_true', help='start with the CBF safety filter off')
    ap.add_argument('--hold', type=float, default=None, help='hold per shape [s] (scripted sequences)')
    ap.add_argument('--inject', nargs='*', default=[], help='faults KIND:DRONE@SECONDS')
    ap.add_argument('--drones', type=int, default=4, choices=[1, 2, 3, 4])
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--speed', type=float, default=1.0, help='start speed (0.5, 1, 2, 4)')
    ap.add_argument('--save', default=None, help='replay only: save a GIF instead of opening a window')
    ap.add_argument('--today', action='store_true', help="rehearse today's lab setup instead of the final design")
    args = ap.parse_args()
    from config import site
    if args.sim and not args.today:
        site.use_final_layout()

    import matplotlib
    if args.save:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter
    analyze_run.style(plt)
    plt.rcParams['axes.grid'] = False

    if args.save:
        if not args.replay:
            sys.exit('--save works with --replay (fly a live run first, then replay its log with --save).')
        names, frames, title = load_replay(args.replay)
        fig = plt.figure(figsize=(14, 8))
        scene = Scene(fig, names, title, controls=False)
        step = max(1, round(2 * args.speed))                  # frames are 50 ms apart; GIF at 10 fps
        ks = list(range(0, len(frames), step)) + [len(frames) - 1]
        anim = FuncAnimation(fig, lambda i: scene.draw(frames, ks[i], playback=True), frames=len(ks),
                             cache_frame_data=False)
        anim.save(args.save, writer=PillowWriter(fps=10), dpi=70)
        print(f'Saved {args.save} ({len(ks)} frames)')
        return anim

    fig = plt.figure(figsize=(15, 9))
    if args.sim:
        console = Console(fig, args, live=LiveSource(args))
    else:
        console = Console(fig, args, replay=load_replay(args.replay))
    anim = FuncAnimation(fig, console.tick, interval=60, cache_frame_data=False)
    fig._console = console                                     # keep the widgets alive
    plt.show()
    if console.live and console.live.started and console.live.summary is None:
        console.live.mission.interrupt.set()
        console.live.queue.put('land')
    return anim


if __name__ == '__main__':
    main()
