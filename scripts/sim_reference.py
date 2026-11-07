"""Simulation reference for the V-model: run every V&V scenario in the simulator
over many random seeds and store the expected value of every metric (mean,
standard deviation, worst). Hardware runs are later compared against this file
with scripts/compare_to_reference.py.

    python -m scripts.sim_reference              # 20 seeds (about 1 minute)
    python -m scripts.sim_reference --seeds 5    # quick

Writes:
  docs/figures/sim_reference.json   numbers, per scenario and metric
  docs/SIM_REFERENCE.md             the same as a readable table
  docs/figures/replay.json          one run per scenario, for the replay page and the animation
"""
import argparse
import contextlib
import csv
import io
import json
import os
import tempfile

import numpy as np

from config import arena, lighthouse
from gcs.mission import Mission, build_sequence
from scripts import cf_common as dc
from scripts import vv_metrics as vm
from sim.sim_swarm import SimSwarm

NAMES = ['cf1', 'cf2', 'cf3', 'cf4']
FAULT_AT = 20.0
OUT_DIR = os.path.join(dc.ROOT, 'docs', 'figures')

# scenario: (sequence, drones, use_cbf, test ladder step, what it stands for)
SCENARIOS = {
    'hover':      ('hover', ['cf1'], True, 3, 'One drone, 30 s hover'),
    'show_cbf':   ('show', NAMES, True, 6, 'Four drones, full shape show, CBF on'),
    'show_base':  ('show', NAMES, False, 6, 'Same show, CBF off (unfiltered baseline)'),
    'sync':       ('sync', NAMES, True, 5, 'Sync check: parallel and pair moves'),
    'cross_cbf':  ('cross', NAMES, True, 6, 'Crossing stress test, CBF on'),
    'cross_base': ('cross', NAMES, False, None, 'Crossing stress test, CBF off (sim only)'),
}
FAULTS = ('link', 'battery', 'flyaway', 'jump', 'lighthouse')


def run(sequence, names, use_cbf, seed, hold=None, faults=()):
    sim = SimSwarm(names=names, seed=seed)
    m = Mission(sim, names, use_cbf=use_cbf, tag=f'ref_{sequence}', faults=faults, out=lambda *a: None)
    with contextlib.redirect_stdout(io.StringIO()):
        return m.run(build_sequence(sequence, len(names), hold))


def replay_data(s, label, stride=2):
    """Compact per-frame data of one run: true positions (simulator), goals, step,
    smallest ellipsoid distance. Every `stride`-th control cycle (10 Hz)."""
    rows = list(csv.DictReader(open(s['files']['csv'])))
    names = s['drones']
    by_t = {}
    for r in rows:
        by_t.setdefault(r['t'], {})[r['drone']] = r
    times = sorted(by_t, key=float)[::stride]
    e = np.array([arena.R_XY, arena.R_XY, arena.R_Z])
    frames = {'t': [], 'step': [], 'phase': [], 'min': [], 'pos': {n: [] for n in names}, 'goal': {n: [] for n in names},
              'nbs': {n: [] for n in names}}
    for t in times:
        f = by_t[t]
        if len(f) < len(names):
            continue
        p = {}
        for n in names:
            r = f[n]
            key = ('true_x', 'true_y', 'true_z') if r['true_x'] else ('x', 'y', 'z')
            p[n] = [round(float(r[k]), 3) for k in key]
            g = [r['goal_x'], r['goal_y'], r['goal_z']]
            frames['goal'][n].append([round(float(v), 3) for v in g] if g[0] else None)
            frames['pos'][n].append(p[n])
            frames['nbs'][n].append(int(r['n_bs']) if r.get('n_bs') else None)
        air = [n for n in names if p[n][2] > 0.1]
        m = min((float(np.linalg.norm((np.array(p[a]) - np.array(p[b])) / e))
                 for i, a in enumerate(air) for b in air[i + 1:]), default=None)
        frames['t'].append(round(float(t), 2))
        frames['step'].append(f[names[0]]['step'])
        frames['phase'].append(f[names[0]]['phase'])
        frames['min'].append(None if m is None else round(m, 3))
    events = [json.loads(line) for line in open(s['files']['events'])]
    events = [{'t': ev['t'], 'event': ev['event'], 'detail': ev.get('detail') or ev.get('reason') or ev.get('step', '')}
              for ev in events if ev['event'] in ('safety', 'land_all', 'takeoff', 'step_done')]
    return {'label': label, 'drones': names, 'outcome': s['outcome'], 'use_cbf': s['use_cbf'],
            'frames': frames, 'events': events,
            'summary': {k: s.get(k) for k in ('transitions_completed', 'arrival_spread_max_s', 'hold_rms_max_m',
                                               'min_ellipsoid_metric_measured', 'min_ellipsoid_metric_true')}}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seeds', type=int, default=20)
    args = ap.parse_args()
    from config import site
    site.use_final_layout()          # the reference is for the final 4-station design
    dc.LOGS_DIR = tempfile.mkdtemp(prefix='crazyformation_ref_')   # reference runs never mix with logs/
    seeds = range(1, args.seeds + 1)
    ref = {'seeds': args.seeds, 'lighthouse': {'planned': lighthouse.planned_only(), 'stations': lighthouse.configured()},
           'config': {k: getattr(arena, k) for k in (
        'R_XY', 'R_Z', 'CBF_MARGIN', 'CBF_GAMMA', 'V_MAX', 'A_MAX', 'LINK_TIMEOUT', 'FORMATION_TOL',
        'SETPOINT_LEAD', 'TELEMETRY_PERIOD_MS')}, 'scenarios': {}, 'faults': {}}
    replay = {}

    for key, (seq, names, cbf, step, label) in SCENARIOS.items():
        hold = 30.0 if seq == 'hover' else None
        n_seeds = list(seeds)[:5] if seq == 'hover' else seeds
        runs = [run(seq, names, cbf, k, hold) for k in n_seeds]
        per_metric = {}
        for s in runs:
            vals = vm.from_summary(s)
            if seq == 'hover':
                vals = {'V1.4_jitter': vm.hover_jitter_mm(s), 'V3.1_age_p95': vals['V3.1_age_p95'],
                        'R2_rate': vals['R2_rate']}
            for mid, v in vals.items():
                per_metric.setdefault(mid, []).append(v)
        completed = sum(s['outcome'] == 'completed' for s in runs)
        ref['scenarios'][key] = {
            'label': label, 'sequence': seq, 'drones': len(names), 'use_cbf': cbf, 'ladder_step': step,
            'runs': len(runs), 'completed': completed,
            'metrics': {mid: vm.stats(v, vm.METRICS[mid][3]) for mid, v in per_metric.items()}}
        if key in ('show_cbf', 'cross_cbf', 'cross_base'):
            replay[key] = replay_data(runs[0], label)
        print(f'{key:<11} {completed}/{len(runs)} completed')

    for kind in FAULTS:
        runs = [run('show', NAMES, True, k, 3.0, faults=[(kind, 'cf2', FAULT_AT)]) for k in list(seeds)[:10]]
        fm = [vm.fault_metrics(s, FAULT_AT) for s in runs]
        caught = [f for f in fm if f is not None]
        ref['faults'][kind] = {
            'runs': len(runs), 'detected': len(caught), 'detected_as': sorted({f['kind'] for f in caught}),
            'min_true': min(s['min_ellipsoid_metric_true'] for s in runs),
            'metrics': {'V6.3_detect': vm.stats([f['V6.3_detect'] for f in caught], 'low'),
                        'V6.4_land_ms': vm.stats([f['V6.4_land_ms'] for f in caught], 'low')}}
        if kind == 'flyaway':
            replay['fault_flyaway'] = replay_data(runs[0], 'Flyaway injected on cf2 at 20 s, CBF on')
        print(f'fault {kind:<8} {len(caught)}/{len(runs)} detected')

    os.makedirs(OUT_DIR, exist_ok=True)
    with open(os.path.join(OUT_DIR, 'sim_reference.json'), 'w') as f:
        json.dump(ref, f, indent=1)
    with open(os.path.join(OUT_DIR, 'replay.json'), 'w') as f:
        json.dump(replay, f, separators=(',', ':'))
    write_markdown(ref)
    print('Wrote docs/figures/sim_reference.json, docs/figures/replay.json, docs/SIM_REFERENCE.md')


def write_markdown(ref):
    lines = ['# Simulation reference (expected values for the V-model)', '',
             f"Generated by `python -m scripts.sim_reference` with {ref['seeds']} random seeds per scenario "
             '(5 for hover, 10 per fault). Each value is computed exactly like the hardware value will be '
             '(scripts/vv_metrics.py). Compare hardware runs with `python -m scripts.compare_to_reference`.', '',
             'The simulator models Lighthouse from the planned base station poses in config/lighthouse.py '
             '(4 base stations at the wall centres, 3.2 m, tilted 36 to 38 deg): see sim/lighthouse_model.py.', '',
             'Worst = the worst run (largest when smaller is better, smallest when larger is better). '
             'Pass is judged on the worst run.', '']
    for key, sc in ref['scenarios'].items():
        step = f"test ladder step {sc['ladder_step']}" if sc['ladder_step'] else 'simulation only'
        lines += [f"## {sc['label']} ({step})", '',
                  f"{sc['completed']} of {sc['runs']} runs completed.", '',
                  '| Test | Metric | Target | Mean | Std | Worst | Meets target (worst) |', '|---|---|---|---|---|---|---|']
        for mid, st in sc['metrics'].items():
            if st is None:
                continue
            label, unit, target, better = vm.METRICS[mid]
            tgt = '--' if target is None else f"{'at most' if better == 'low' else 'at least'} {vm.fmt(target)} {unit}"
            ok = vm.meets(st['worst'], mid)
            lines.append(f"| {mid.split('_')[0]} | {label} | {tgt} | {vm.fmt(st['mean'])} | {vm.fmt(st['std'])} | "
                         f"{vm.fmt(st['worst'])} {unit} | {'--' if ok is None else ('yes' if ok else 'NO')} |")
        lines.append('')
    lines += ['## Failure injection (fault on cf2 at 20 s, CBF on)', '',
              '| Fault | Detected | Detected as | Detection delay worst | Land command worst | Closest pair (true) |',
              '|---|---|---|---|---|---|']
    for kind, fd in ref['faults'].items():
        d, l_ = fd['metrics']['V6.3_detect'], fd['metrics']['V6.4_land_ms']
        lines.append(f"| {kind} | {fd['detected']} of {fd['runs']} | {', '.join(fd['detected_as'])} | "
                     f"{vm.fmt(d['worst'] if d else None)} s | {vm.fmt(l_['worst'] if l_ else None)} ms | "
                     f"{vm.fmt(fd['min_true'])} |")
    with open(os.path.join(dc.ROOT, 'docs', 'SIM_REFERENCE.md'), 'w') as f:
        f.write('\n'.join(lines) + '\n')


if __name__ == '__main__':
    main()
