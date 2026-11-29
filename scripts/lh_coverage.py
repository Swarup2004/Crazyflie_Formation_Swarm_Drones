"""Lighthouse coverage of the flight volume for the base station poses in
config/lighthouse.py, with the same rules as the simulator (sim/lighthouse_model.py)
and the coverage planner. No hardware needed (V&V test V1.3, simulation side).

    python -m scripts.lh_coverage

Prints, for the whole flight volume (inside the geofence, floor to the fence
ceiling) and for every slot of every shape, how often a drone gets a good fix
(2+ confident base stations crossing at 30 deg or more), a weak fix, one base
station, or none. Writes docs/figures/lh_coverage.png and lh_coverage.json.
"""
import json
import os

import numpy as np

from config import arena, lighthouse
from gcs.planner.shapes import SHAPES, make_shape
from gcs.swarm_manager import start_layout
from scripts import analyze_run
from scripts import cf_common as dc
from sim.lighthouse_model import GOOD, NONE, SINGLE, WEAK, LighthouseModel

LEVELS = [GOOD, WEAK, SINGLE, NONE]
OUT = os.path.join(dc.ROOT, 'docs', 'figures')


def volume_stats(model, step=0.2):
    lo, hi = arena.fence_min(), arena.fence_max()
    xs = np.arange(lo[0], hi[0] + 1e-9, step)
    zs = np.arange(0.1, hi[2] + 1e-9, step)
    counts = dict.fromkeys(LEVELS, 0)
    for x in xs:
        for y in xs:
            for z in zs:
                counts[model.quality((x, y, z))[0]] += 1
    total = sum(counts.values())
    return {k: 100 * v / total for k, v in counts.items()}, total


def slot_check(model):
    rows = []
    for name in SHAPES:
        shape = make_shape(name, 4)
        levels = [model.quality(p)[0] for p in shape.positions(0.0)]
        rows.append((name, levels))
    starts = [model.quality(p)[0] for p in start_layout(4)]
    return rows, starts


def figure(model, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    analyze_run.style(plt)
    heights = sorted({0.3, 1.0, min(2.0, arena.fence_max()[2]), arena.fence_max()[2]})
    xs = np.linspace(-3, 3, 61)
    cmap = ListedColormap(['#2a78d6', '#9cc3ea', '#eda100', '#b9481a'])
    fig, axes = plt.subplots(1, len(heights), figsize=(16, 4.6))
    for ax, z in zip(axes, heights):
        grid = np.array([[LEVELS.index(model.quality((x, y, z))[0]) for x in xs] for y in xs])
        ax.imshow(grid, origin='lower', extent=(-3, 3, -3, 3), cmap=cmap, vmin=-0.5, vmax=3.5)
        lo, hi = arena.fence_min(), arena.fence_max()
        ax.add_patch(plt.Rectangle((lo[0], lo[1]), hi[0] - lo[0], hi[1] - lo[1], fill=False, ls='--',
                                   color=analyze_run.INK, lw=1))
        for bs in lighthouse.configured():
            x, y, _ = bs['position']
            ax.plot(x, y, 's', color=analyze_run.INK, ms=9, clip_on=False)
        ax.set_title(f'z = {z:.1f} m')
        ax.set_xlabel('x [m]')
        ax.grid(False)
    axes[0].set_ylabel('y [m]')
    handles = [plt.Rectangle((0, 0), 1, 1, color=cmap(i)) for i in range(4)]
    fig.legend(handles, ['good fix (2+ confident, crossing 30 deg+)', 'weak fix (2+ usable)', 'one base station',
                         'none'], loc='lower center', ncol=4, bbox_to_anchor=(0.5, -0.06), frameon=False)
    fig.suptitle(f'Lighthouse coverage, {len(lighthouse.configured())} base stations (squares; dashed = geofence)',
                 fontsize=12)
    fig.savefig(path, dpi=150, bbox_inches='tight')
    plt.close(fig)


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument('--final', action='store_true', help='the final 4-station plan instead of what is installed')
    args = ap.parse_args()
    from config import site
    if args.final:
        site.use_final_layout()
    print(f'Layout: {site.describe()}')
    model = LighthouseModel()
    stats, n = volume_stats(model)
    slots, starts = slot_check(model)
    planned = '(PLANNED poses)' if lighthouse.planned_only() else '(measured poses)'
    print(f'Base stations {planned}:')
    for bs in lighthouse.configured():
        r = np.array(lighthouse.rotation_matrix(bs))
        print(f"  ch {bs['channel']}  {bs.get('wall', '')}  at {bs['position']}  facing "
              f"{np.degrees(np.arctan2(r[1, 0], r[0, 0])):+.0f} deg, "
              f"tilt {np.degrees(-np.arcsin(np.clip(r[2, 0], -1, 1))):.0f} deg down")
    print(f'\nFlight volume inside the geofence, floor to {arena.fence_max()[2]:.1f} m ({n} points):')
    for k in LEVELS:
        print(f'  {k:<7} {stats[k]:5.1f} %')
    print('\nShape slots (4 drones):')
    for name, levels in slots:
        print(f'  {name:<16} ' + ', '.join(levels))
    print('  start spots      ' + ', '.join(starts))
    os.makedirs(OUT, exist_ok=True)
    stem = 'lh_coverage' if len(lighthouse.configured()) == 4 else f'lh_coverage_{len(lighthouse.configured())}bs'
    figure(model, os.path.join(OUT, stem + '.png'))
    with open(os.path.join(OUT, stem + '.json'), 'w') as f:
        json.dump({'planned': lighthouse.planned_only(), 'volume_percent': stats, 'points': n,
                   'slots': {k: v for k, v in slots}, 'starts': starts}, f, indent=1)
    print(f'\nWrote docs/figures/{stem}.png and {stem}.json')


if __name__ == '__main__':
    main()
