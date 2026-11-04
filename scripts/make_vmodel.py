"""V-model diagram and flight animations for the slides.

    python -m scripts.make_vmodel

Needs docs/figures/replay.json (python -m scripts.sim_reference). Writes
docs/figures/vmodel.png, sim_show.gif and sim_cross_compare.gif.
"""
import json
import os

import numpy as np

from config import arena
from scripts import analyze_run
from scripts import cf_common as dc

OUT = os.path.join(dc.ROOT, 'docs', 'figures')
DONE, NEXT = analyze_run.SERIES[0], analyze_run.SERIES[1]


def vmodel():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import FancyArrowPatch, FancyBboxPatch
    analyze_run.style(plt)
    fig, ax = plt.subplots(figsize=(13, 6.6))
    ax.set_xlim(0, 13)
    ax.set_ylim(0, 6.6)
    ax.axis('off')
    w, h = 3.3, 0.95
    left = [('Client need', 'problem statement: shapes, no collisions', 0.3, 5.3),
            ('Requirements', 'FR1 to FR6, NFR1 to NFR6, Section 5', 1.1, 4.05),
            ('Architecture', 'centralized star, one radio, modules', 1.9, 2.8),
            ('Module design', 'planner, CBF, safety, state server', 2.7, 1.55)]
    right = [('Validation', 'final show vs Section 5 (30 Nov)', 9.4, 5.3, NEXT),
             ('System verification', 'ground and flight tests vs sim reference', 8.6, 4.05, NEXT),
             ('Integration in simulation', 'sim reference: 20 seeds per scenario', 7.8, 2.8, DONE),
             ('Unit tests', '32 automated tests', 7.0, 1.55, DONE)]

    def box(x, y, title, sub, ec, fc):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0.02,rounding_size=0.08', fc=fc, ec=ec, lw=1.8))
        ax.text(x + w / 2, y + h * 0.64, title, ha='center', va='center', fontsize=11, weight='bold',
                color=analyze_run.INK)
        ax.text(x + w / 2, y + h * 0.28, sub, ha='center', va='center', fontsize=8.6, color=analyze_run.INK_2)

    for t, s, x, y in left:
        box(x, y, t, s, DONE, '#eef4fc')
    for t, s, x, y, c in right:
        box(x, y, t, s, c, '#eef4fc' if c == DONE else '#fdf0ea')
    box(4.85, 0.25, 'Implementation', 'Python ground station + simulator', DONE, '#eef4fc')
    # the V legs
    for (_, _, x, y), nxt in zip(left, left[1:] + [(None, None, 4.85, 0.25)]):
        ax.add_patch(FancyArrowPatch((x + w / 2, y), (nxt[2] + w / 2 - (0 if nxt[0] else 0), nxt[3] + h),
                                     arrowstyle='-|>', mutation_scale=12, color='#8b8a85', lw=1.2))
    rr = right[::-1]
    ax.add_patch(FancyArrowPatch((4.85 + w / 2, 0.25 + h), (rr[0][2] + w / 2, rr[0][3]), arrowstyle='-|>',
                                 mutation_scale=12, color='#8b8a85', lw=1.2))
    for a, b in zip(rr, rr[1:]):
        ax.add_patch(FancyArrowPatch((a[2] + w / 2, a[3] + h), (b[2] + w / 2, b[3]), arrowstyle='-|>',
                                     mutation_scale=12, color='#8b8a85', lw=1.2))
    # verification links
    labels = ['validated by', 'verified by', 'verified by', 'tested by']
    for (_, _, xl, yl), (_, _, xr, yr, _), lab in zip(left, right, labels):
        ax.add_patch(FancyArrowPatch((xr, yr + h / 2), (xl + w, yl + h / 2), arrowstyle='-|>', mutation_scale=10,
                                     color='#b9b8b2', lw=1, ls='--'))
        ax.text((xl + w + xr) / 2, yl + h / 2 + 0.1, lab, ha='center', fontsize=8.5, color=analyze_run.INK_2)
    ax.text(6.5, 6.35, 'V-model: each level on the right checks the level opposite it on the left',
            ha='center', fontsize=12.5, weight='bold', color=analyze_run.INK)
    ax.text(0.3, 0.55, 'Simulation reference = the expected value\nof every metric. Hardware results are\n'
            'compared against it (compare_to_reference).', ha='left', va='center', fontsize=9, color=DONE,
            style='italic')
    ax.plot([], [], 's', color=DONE, label='done')
    ax.plot([], [], 's', color=NEXT, label='next (hardware, weeks 2 to 4)')
    ax.legend(loc='lower right', frameon=False, fontsize=9)
    fig.savefig(os.path.join(OUT, 'vmodel.png'), dpi=170, bbox_inches='tight')
    plt.close(fig)


def _setup_top(ax, title):
    lo, hi = arena.fence_min(), arena.fence_max()
    ax.set_xlim(-2.0, 2.0)
    ax.set_ylim(-2.0, 2.0)
    ax.set_aspect('equal')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_title(title)


def animate_show(replay, stride=4, fps=10):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter
    analyze_run.style(plt)
    r = replay['show_cbf']
    f = r['frames']
    names = r['drones']
    idx = list(range(0, len(f['t']), stride))
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 4.6), gridspec_kw={'width_ratios': [1, 1.25]})
    _setup_top(a1, 'Top view')
    a2.set_xlim(-2.0, 2.0)
    a2.set_ylim(0, 2.2)
    a2.set_xlabel('x [m]')
    a2.set_ylabel('z [m]')
    a2.set_title('Side view')
    dots1, dots2, goals1, trails = [], [], [], []
    for i, n in enumerate(names):
        c = analyze_run.SERIES[i]
        trails.append(a1.plot([], [], color=c, lw=1, alpha=0.5)[0])
        goals1.append(a1.plot([], [], 'o', mfc='none', mec=c, ms=11, mew=1.5)[0])
        dots1.append(a1.plot([], [], 'o', color=c, ms=8, label=n)[0])
        dots2.append(a2.plot([], [], 'o', color=c, ms=8)[0])
    a1.legend(loc='upper left', ncol=4, fontsize=8)
    txt = fig.suptitle('', fontsize=12)

    def upd(k):
        j = idx[k]
        for i, n in enumerate(names):
            p = f['pos'][n][j]
            dots1[i].set_data([p[0]], [p[1]])
            dots2[i].set_data([p[0]], [p[2]])
            tr = np.array(f['pos'][n][max(0, j - 30):j + 1])
            trails[i].set_data(tr[:, 0], tr[:, 1])
            g = f['goal'][n][j]
            goals1[i].set_data(([g[0]], [g[1]]) if g else ([], []))
        m = f['min'][j]
        txt.set_text(f"Simulation, CBF on   t = {f['t'][j]:5.1f} s   step: {f['step'][j]}   "
                     f"closest pair: {'--' if m is None else f'{m:.2f}'}")
        return dots1 + dots2 + goals1 + trails

    anim = FuncAnimation(fig, upd, frames=len(idx), blit=False)
    anim.save(os.path.join(OUT, 'sim_show.gif'), writer=PillowWriter(fps=fps), dpi=80)
    plt.close(fig)


def animate_cross(replay, stride=2, fps=10):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter
    analyze_run.style(plt)
    runs = [replay['cross_base'], replay['cross_cbf']]
    names = runs[0]['drones']
    n_frames = max(len(r['frames']['t']) for r in runs)
    idx = list(range(0, n_frames, stride))
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.8))
    arts = []
    for ax, r, title in zip(axes, runs, ['CBF off (baseline)', 'CBF on']):
        _setup_top(ax, title)
        ax.set_xlim(-1.2, 1.2)
        ax.set_ylim(-1.2, 1.2)
        dots, trails = [], []
        for i, n in enumerate(names):
            c = analyze_run.SERIES[i]
            trails.append(ax.plot([], [], color=c, lw=1, alpha=0.5)[0])
            dots.append(ax.plot([], [], 'o', color=c, ms=9)[0])
        lab = ax.text(0.02, 0.02, '', transform=ax.transAxes, fontsize=10)
        arts.append((r, dots, trails, lab))
    fig.suptitle('Crossing test in simulation: same paths, with and without the CBF', fontsize=12)

    def upd(k):
        out = []
        for r, dots, trails, lab in arts:
            f = r['frames']
            j = min(idx[k], len(f['t']) - 1)
            for i, n in enumerate(names):
                p = f['pos'][n][j]
                dots[i].set_data([p[0]], [p[1]])
                tr = np.array(f['pos'][n][max(0, j - 40):j + 1])
                trails[i].set_data(tr[:, 0], tr[:, 1])
            m = f['min'][j]
            low = m is not None and m < 1
            lab.set_text(f"closest pair {'--' if m is None else f'{m:.2f}'}" + ('  INSIDE KEEP-OUT' if low else ''))
            lab.set_color('#b9481a' if low else analyze_run.INK)
            out += dots + trails + [lab]
        return out

    anim = FuncAnimation(fig, upd, frames=len(idx), blit=False)
    anim.save(os.path.join(OUT, 'sim_cross_compare.gif'), writer=PillowWriter(fps=fps), dpi=80)
    plt.close(fig)


def main():
    vmodel()
    replay = json.load(open(os.path.join(OUT, 'replay.json')))
    animate_show(replay)
    animate_cross(replay)
    print('Wrote docs/figures/vmodel.png, sim_show.gif, sim_cross_compare.gif')


if __name__ == '__main__':
    main()
