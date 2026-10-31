"""Metrics and figures from run logs, for the check-in slides and the report.

    python -m scripts.analyze_run logs/<stamp>_show_sim_cbf_summary.json
    python -m scripts.analyze_run --compare logs/<a>_summary.json logs/<b>_summary.json
    python -m scripts.analyze_run --hover logs/<stamp>_hover_real_cbf_summary.json   # hover jitter (R1)

One run: prints the per-step table and writes PNGs next to the log:
  _paths.png     top and side view of every drone, with the slots
  _distance.png  smallest ellipsoid distance between any two drones over time (>= 1 is safe)
  _error.png     distance of every drone from its goal over time
Compare: a markdown table of the main metrics, plus _compare_distance.png with
the smallest ellipsoid distance of every run over time.
"""
import argparse
import csv
import itertools
import json
import os

import numpy as np

from config import arena

# Reference categorical palette (light mode), fixed order: blue, orange, aqua, yellow.
SERIES = ['#2a78d6', '#eb6834', '#1baf7a', '#eda100']
INK, INK_2, GRID, SURFACE = '#0b0b0b', '#52514e', '#e4e3df', '#fcfcfb'


def style(plt):
    plt.rcParams.update({
        'figure.facecolor': SURFACE, 'axes.facecolor': SURFACE, 'savefig.facecolor': SURFACE,
        'axes.edgecolor': GRID, 'axes.labelcolor': INK_2, 'xtick.color': INK_2, 'ytick.color': INK_2,
        'text.color': INK, 'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8,
        'axes.spines.top': False, 'axes.spines.right': False, 'lines.linewidth': 2.0,
        'font.size': 10, 'axes.titlesize': 11, 'legend.frameon': False})


def load(summary_path):
    s = json.load(open(summary_path))
    rows = list(csv.DictReader(open(s['files']['csv'])))
    return s, rows


def f(v):
    return float(v) if v not in ('', None) else np.nan


def by_drone(rows, names):
    out = {}
    for n in names:
        r = [x for x in rows if x['drone'] == n]
        out[n] = {k: np.array([f(x[k]) for x in r]) for k in
                  ('t', 'x', 'y', 'z', 'goal_x', 'goal_y', 'goal_z', 'true_x', 'true_y', 'true_z')}
        out[n]['phase'] = [x['phase'] for x in r]
        out[n]['step'] = [x['step'] for x in r]
    return out


def min_distance_series(d, names, key='xyz'):
    """Smallest ellipsoid distance between any pair, per time sample (drones in the air)."""
    cols = [k for k in key] if key == 'xyz' else ['true_x', 'true_y', 'true_z']
    t = d[names[0]]['t']
    e = np.array([arena.R_XY, arena.R_XY, arena.R_Z])
    m = np.full(len(t), np.inf)
    for a, b in itertools.combinations(names, 2):
        n = min(len(d[a]['t']), len(d[b]['t']))
        pa = np.column_stack([d[a][c][:n] for c in cols])
        pb = np.column_stack([d[b][c][:n] for c in cols])
        air = (pa[:, 2] > 0.1) & (pb[:, 2] > 0.1)
        dist = np.linalg.norm((pa - pb) / e, axis=1)
        dist[~air] = np.inf
        m[:n] = np.minimum(m[:n], dist)
    m[np.isinf(m)] = np.nan
    return t, m


def plot_run(summary_path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    style(plt)
    s, rows = load(summary_path)
    names = s['drones']
    d = by_drone(rows, names)
    base = s['files']['csv'][:-4]
    sim = not s['real']

    # paths: top and side view
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.6))
    for i, n in enumerate(names):
        c = SERIES[i % len(SERIES)]
        ax[0].plot(d[n]['x'], d[n]['y'], color=c, lw=1.5, label=n)
        ax[1].plot(d[n]['x'], d[n]['z'], color=c, lw=1.5)
        # slots = goals of the moves (a rotating formation's moving targets are left out)
        mv = np.array([ph == 'move' for ph in d[n]['phase']])
        g = np.column_stack([d[n]['goal_x'], d[n]['goal_y'], d[n]['goal_z']])[mv]
        g = np.unique(np.round(g[~np.isnan(g).any(axis=1)], 3), axis=0)
        ax[0].scatter(g[:, 0], g[:, 1], s=40, facecolors='none', edgecolors=c, linewidths=1.5, zorder=3)
        ax[1].scatter(g[:, 0], g[:, 2], s=40, facecolors='none', edgecolors=c, linewidths=1.5, zorder=3)
    ax[0].set(xlabel='x [m]', ylabel='y [m]', title='Top view (circles = slots)', aspect='equal')
    ax[1].set(xlabel='x [m]', ylabel='z [m]', title='Side view', aspect='equal')
    fig.legend(*ax[0].get_legend_handles_labels(), loc='lower center', ncol=len(names),
               bbox_to_anchor=(0.5, -0.04))
    fig.savefig(base + '_paths.png', dpi=160, bbox_inches='tight')
    plt.close(fig)

    # smallest ellipsoid distance over time
    if len(names) >= 2:
        fig, ax = plt.subplots(figsize=(9, 3.6))
        t, m = min_distance_series(d, names)
        ax.plot(t, m, color=SERIES[0], label='measured (onboard estimate)')
        if sim:
            t2, m2 = min_distance_series(d, names, key='true')
            ax.plot(t2, m2, color=SERIES[1], lw=1.5, ls='--', label='true (simulator)')
        ax.axhline(1.0, color=INK, lw=1, ls=':')
        ax.text(t[-1], 1.0, ' keep-out boundary (1)', va='bottom', ha='right', color=INK_2, fontsize=9)
        ax.set(xlabel='time [s]', ylabel='smallest ellipsoid distance', ylim=(0, max(6, np.nanmax(m) * 1.05)),
               title=f"Separation, CBF {'on' if s['use_cbf'] else 'off'}")
        ax.legend(loc='upper right')
        fig.savefig(base + '_distance.png', dpi=160, bbox_inches='tight')
        plt.close(fig)

    # distance to goal over time
    fig, ax = plt.subplots(figsize=(9, 3.6))
    for i, n in enumerate(names):
        p = np.column_stack([d[n]['x'], d[n]['y'], d[n]['z']])
        g = np.column_stack([d[n]['goal_x'], d[n]['goal_y'], d[n]['goal_z']])
        ax.plot(d[n]['t'], 100 * np.linalg.norm(p - g, axis=1), color=SERIES[i % len(SERIES)], lw=1.5, label=n)
    ax.axhline(100 * arena.FORMATION_TOL, color=INK, lw=1, ls=':')
    ax.set(xlabel='time [s]', ylabel='distance to goal [cm]', yscale='log', title='Distance to goal')
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.18), ncol=len(names))
    fig.savefig(base + '_error.png', dpi=160, bbox_inches='tight')
    plt.close(fig)

    print(f"Run: {summary_path}\noutcome: {s['outcome']}, CBF {'on' if s['use_cbf'] else 'off'}")
    print(f"{'step':<16} {'plan ms':>8} {'T s':>6} {'arrive spread s':>16} {'all within eps s':>17} "
          f"{'hold RMS cm':>12} {'min dist':>9}")
    for st in s['steps']:
        def fmt(v, k=1, sc=1):
            return '--' if v is None else f'{v * sc:.{k}f}'
        print(f"{st['step']:<16} {fmt(st['plan_ms'], 2):>8} {fmt(st['duration_planned']):>6} "
              f"{fmt(st['arrival_spread'], 2):>16} {fmt(st['transition_time'], 2):>17} "
              f"{fmt(st['hold_rms_m'], 1, 100):>12} {fmt(st['min_metric'], 2):>9}")
    print(f'Figures: {base}_paths.png, _distance.png, _error.png')


def hover_jitter(summary_path):
    s, rows = load(summary_path)
    print(f'Hover jitter (standard deviation over the hold), {summary_path}')
    print(f"{'drone':<6} {'x mm':>6} {'y mm':>6} {'z mm':>6} {'samples':>8}")
    for n in s['drones']:
        p = np.array([[f(r['x']), f(r['y']), f(r['z'])] for r in rows
                      if r['drone'] == n and r['phase'] == 'hold'])
        if len(p) < 5:
            print(f'{n:<6} not enough hold samples')
            continue
        sd = 1000 * p.std(axis=0)
        print(f'{n:<6} {sd[0]:6.1f} {sd[1]:6.1f} {sd[2]:6.1f} {len(p):8d}')


def compare(paths):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    style(plt)
    print('| run | CBF | outcome | transitions done | min distance (measured) | min distance (true, sim) |'
          ' max arrival spread s | mean time to all-within-eps s |')
    print('|---|---|---|---|---|---|---|---|')
    fig, ax = plt.subplots(figsize=(9, 3.6))
    for i, p in enumerate(paths):
        s, rows = load(p)
        names = s['drones']
        tts = [st['transition_time'] for st in s['steps'] if st['transition_time'] is not None]
        true = s.get('min_ellipsoid_metric_true')
        spread = s['arrival_spread_max_s']
        true_txt = '--' if true is None else f'{true:.2f}'
        spread_txt = '--' if spread is None else f'{spread:.2f}'
        tt_txt = '--' if not tts else f'{np.mean(tts):.2f}'
        print(f"| {os.path.basename(p).replace('_summary.json', '')} | {'on' if s['use_cbf'] else 'off'} | "
              f"{s['outcome']} | {s['transitions_completed']} of {len(s['steps'])} | "
              f"{s['min_ellipsoid_metric_measured']:.2f} | {true_txt} | {spread_txt} | {tt_txt} |")
        d = by_drone(rows, names)
        key = 'true' if not s['real'] else 'xyz'
        t, m = min_distance_series(d, names, key=key)
        label = 'CBF on' if s['use_cbf'] else 'CBF off (baseline)'
        ax.plot(t, m, color=SERIES[i % len(SERIES)], label=label, zorder=3 if not s['use_cbf'] else 2)
        ylabel = 'smallest ellipsoid distance' + (' (true, simulator)' if key == 'true' else '')
    ax.axhline(1.0, color=INK, lw=1, ls=':')
    ax.set(xlabel='time [s]', ylabel=ylabel, ylim=(0, 6), title='Same transitions, with and without the CBF')
    ax.text(ax.get_xlim()[1], 1.0, 'keep-out boundary ', va='bottom', ha='right', color=INK_2, fontsize=9)
    ax.legend(loc='upper right')
    out = json.load(open(paths[0]))['files']['csv'][:-4] + '_compare_distance.png'
    fig.savefig(out, dpi=160, bbox_inches='tight')
    print(f'\nFigure: {out}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('summary', nargs='*')
    ap.add_argument('--compare', nargs='+', default=None)
    ap.add_argument('--hover', default=None)
    args = ap.parse_args()
    if args.compare:
        compare(args.compare)
    if args.hover:
        hover_jitter(args.hover)
    for p in args.summary:
        plot_run(p)


if __name__ == '__main__':
    main()
