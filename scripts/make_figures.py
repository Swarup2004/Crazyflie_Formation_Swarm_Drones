"""Rebuild every simulation figure and number used in the slides and the report.
Deterministic (fixed seeds), so the figures can be remade after any code change.

    python -m scripts.make_figures

Writes docs/figures/*.png and docs/figures/sim_results.json.
"""
import contextlib
import io
import json
import os
import shutil

# The figures show the final 4-station design, not the small flight box used today.
from config.site import use_final_layout
use_final_layout()
from config import arena  # noqa: E402
from gcs.mission import Mission, build_sequence
from scripts import analyze_run
from scripts import cf_common as dc
from scripts import downwash_test
from sim.sim_swarm import SimSwarm

OUT = os.path.join(dc.ROOT, 'docs', 'figures')
NAMES = ['cf1', 'cf2', 'cf3', 'cf4']


def run(tag, sequence, names=NAMES, use_cbf=True, faults=(), hold=None, seed=1, starts=None, steps=None):
    sim = SimSwarm(names=names, seed=seed, starts=starts)
    m = Mission(sim, names, use_cbf=use_cbf, tag=tag, faults=faults, out=lambda *a: None)
    with contextlib.redirect_stdout(io.StringIO()):
        s = m.run(steps or build_sequence(sequence, len(names), hold))
    return s, s['files']['csv'][:-4] + '_summary.json'


def copy(src, name):
    shutil.copy(src, os.path.join(OUT, name))


def architecture():
    """Block diagram of the centralized star (Figure 1)."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import FancyArrowPatch, FancyBboxPatch
    analyze_run.style(plt)
    fig, ax = plt.subplots(figsize=(11, 5.2))
    ax.set_xlim(0, 11)
    ax.set_ylim(0, 5.2)
    ax.axis('off')
    blue, grey, ink = analyze_run.SERIES[0], '#f1f0ec', analyze_run.INK

    def box(x, y, w, h, text, fc=grey, ec='#b9b8b2', size=9.5, weight='normal'):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0.02,rounding_size=0.08',
                                    fc=fc, ec=ec, lw=1.2))
        ax.text(x + w / 2, y + h / 2, text, ha='center', va='center', fontsize=size, color=ink, weight=weight)

    def arrow(a, b, text='', style='-|>', color='#6d6c67', off=(0, 0.12)):
        ax.add_patch(FancyArrowPatch(a, b, arrowstyle=style, mutation_scale=12, color=color, lw=1.3))
        if text:
            ax.text((a[0] + b[0]) / 2 + off[0], (a[1] + b[1]) / 2 + off[1], text, ha='center', fontsize=8.5,
                    color=analyze_run.INK_2)

    # ground station
    ax.add_patch(FancyBboxPatch((0.2, 0.3), 6.1, 4.6, boxstyle='round,pad=0.02,rounding_size=0.12',
                                fc='#fcfcfb', ec=blue, lw=1.6))
    ax.text(0.45, 4.6, 'Ground control station (Python + cflib), 20 Hz', fontsize=10.5,
            weight='bold', color=ink)
    box(0.5, 3.35, 2.6, 0.9, 'State server\nposition, velocity,\nbattery, link, age')
    box(3.4, 3.35, 2.6, 0.9, 'Safety monitor\nseparation, fence, link,\nbattery, jump, tracking')
    box(0.5, 1.95, 2.6, 0.9, 'Planner\nshapes, Hungarian,\nsync min-jerk moves')
    box(3.4, 1.95, 2.6, 0.9, 'CBF safety filter\nQP every cycle\n(off = baseline)')
    box(0.5, 0.55, 5.5, 0.9, 'Swarm manager: one Crazyradio, channel 80, E7E7E7E701 to 04\n'
        'takeoff and land onboard, flight by position setpoints')
    arrow((1.8, 3.35), (1.8, 2.85), 'states', off=(0.35, 0))
    arrow((3.1, 2.4), (3.4, 2.4))
    arrow((4.7, 1.95), (4.7, 1.45), 'setpoints', off=(0.45, 0))
    arrow((3.1, 3.8), (3.4, 3.8))
    ax.text(5.1, 4.32, 'land all / hover / E-stop keys', fontsize=8, color=analyze_run.INK_2, ha='center')

    # drones
    for i in range(4):
        y = 3.95 - i * 1.15
        box(7.6, y, 3.1, 0.85, f'cf{i + 1}: onboard EKF (Lighthouse + IMU)\n+ position controller',
            fc='#eef4fc', ec=blue, size=9)
        arrow((6.3, 1.0), (7.6, y + 0.42), style='<|-|>', color=blue)
    ax.text(6.95, 4.95, 'radio star', ha='center', fontsize=9, color=blue)
    ax.text(9.15, 0.12, '4 Lighthouse V2 base stations sweep the 6 x 6 x 6 m arena', ha='center', fontsize=8.5,
            color=analyze_run.INK_2)
    fig.savefig(os.path.join(OUT, 'architecture.png'), dpi=170, bbox_inches='tight')


def main():
    os.makedirs(OUT, exist_ok=True)
    architecture()
    results = {}
    quiet = contextlib.redirect_stdout(io.StringIO())

    show, show_p = run('fig_show', 'show')
    show_b, show_bp = run('fig_show_base', 'show', use_cbf=False)
    cross, cross_p = run('fig_cross', 'cross', hold=2.0)
    cross_b, cross_bp = run('fig_cross_base', 'cross', use_cbf=False, hold=2.0)
    hover, hover_p = run('fig_hover', 'hover', names=['cf1'], hold=30.0)
    with quiet:
        analyze_run.plot_run(show_p)
        analyze_run.plot_run(cross_p)
        analyze_run.compare([cross_bp, cross_p])
    b = show['files']['csv'][:-4]
    copy(b + '_paths.png', 'sim_show_paths.png')
    copy(b + '_distance.png', 'sim_show_distance.png')
    copy(b + '_error.png', 'sim_show_error.png')
    copy(cross['files']['csv'][:-4] + '_paths.png', 'sim_cross_cbf_paths.png')
    copy(cross_b['files']['csv'][:-4] + '_compare_distance.png', 'sim_cross_compare.png')

    faults = {}
    for kind in ('link', 'battery', 'flyaway', 'jump'):
        s, _ = run(f'fig_fault_{kind}', 'show', faults=[(kind, 'cf2', 20.0)], hold=3.0)
        ev = s['safety_events'][0] if s['safety_events'] else {}
        land = [e for e in json.load(open(s['files']['csv'][:-4] + '_summary.json'))['safety_events']]
        events = [json.loads(line) for line in open(s['files']['events'])]
        land_ev = next((e for e in events if e['event'] == 'land_all'), {})
        faults[kind] = {'detected_as': ev.get('kind'), 'detect_delay_s': None if not ev else round(ev['t'] - 20.0, 3),
                        'land_command_ms': land_ev.get('response_ms'), 'outcome': s['outcome'],
                        'min_true_metric': s.get('min_ellipsoid_metric_true'), 'n_events': len(land)}

    # downwash in simulation (the simulator's downwash model is invented; real numbers come in week 3)
    gaps = [0.9, 0.7, 0.55, 0.45, 0.35]
    dw, dw_p = run('fig_downwash', None, names=['cf1', 'cf2'], use_cbf=False,
                   starts=[(0.0, 0.0, 0.0), (downwash_test.SIDE, 0.0, 0.0)], steps=downwash_test.build_steps(gaps))
    dw_res, dw_ok = downwash_test.analyse(dw['files']['csv'], ['cf1', 'cf2'], gaps, 0.05)

    def brief(s):
        return {k: s[k] for k in ('outcome', 'transitions_completed', 'min_ellipsoid_metric_measured',
                                  'plan_ms_max', 'arrival_spread_max_s', 'hold_rms_max_m', 'telemetry_age_ms',
                                  'cbf')} | {'min_true': s.get('min_ellipsoid_metric_true'),
                                             'steps': [{k: st[k] for k in ('step', 'plan_ms', 'duration_planned',
                                                                         'arrival_spread', 'transition_time',
                                                                         'hold_rms_m', 'min_metric')}
                                                       for st in s['steps']]}
    with quiet:
        analyze_run.hover_jitter(hover_p)
    import csv
    import numpy as np
    rows = list(csv.DictReader(open(hover['files']['csv'])))
    p = np.array([[float(r[k]) for k in 'xyz'] for r in rows if r['phase'] == 'hold'])
    results = {'show_cbf': brief(show), 'show_baseline': brief(show_b), 'cross_cbf': brief(cross),
               'cross_baseline': brief(cross_b), 'faults': faults,
               'hover_jitter_mm': (1000 * p.std(axis=0)).round(1).tolist(),
               'downwash': {'gaps': gaps, 'result': dw_res, 'smallest_ok': dw_ok},
               'config': {k: getattr(arena, k) for k in ('R_XY', 'R_Z', 'CBF_MARGIN', 'CBF_GAMMA', 'V_MAX', 'A_MAX',
                                                         'LINK_TIMEOUT', 'FORMATION_TOL', 'SETPOINT_LEAD')}}
    with open(os.path.join(OUT, 'sim_results.json'), 'w') as f:
        json.dump(results, f, indent=1, default=float)

    # downwash figure
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    analyze_run.style(plt)
    fig, ax = plt.subplots(figsize=(6.4, 3.6))
    g = [r[0] for r in dw_res]
    ax.plot(g, [100 * r[2] for r in dw_res], 'o-', color=analyze_run.SERIES[0], label='max z error, lower drone')
    ax.plot(g, [100 * r[1] for r in dw_res], 's-', color=analyze_run.SERIES[1], label='RMS z error, lower drone')
    ax.axhline(5, color=analyze_run.INK, lw=1, ls=':')
    ax.set(xlabel='vertical gap to the drone above [m]', ylabel='z error [cm]',
           title='Downwash test (simulator, invented downwash model)')
    ax.invert_xaxis()
    ax.legend(loc='upper left')
    fig.savefig(os.path.join(OUT, 'sim_downwash.png'), dpi=160, bbox_inches='tight')

    print(json.dumps({k: results[k] for k in ('faults', 'hover_jitter_mm', 'downwash')}, indent=1, default=float))
    for k in ('show_cbf', 'show_baseline', 'cross_cbf', 'cross_baseline'):
        r = results[k]
        print(k, r['outcome'], 'transitions', r['transitions_completed'], 'min meas %.2f true %.2f' % (
            r['min_ellipsoid_metric_measured'], r['min_true']), 'spread', r['arrival_spread_max_s'],
            'rms', r['hold_rms_max_m'], 'plan', r['plan_ms_max'])
    print(f'Figures in {OUT}')


if __name__ == '__main__':
    main()
