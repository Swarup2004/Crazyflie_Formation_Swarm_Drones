"""V&V metrics, computed the SAME way from simulator runs and from hardware runs.

The simulation reference (scripts/sim_reference.py) and the hardware comparison
(scripts/compare_to_reference.py) both use these functions, so a number in the
simulation column and a number in the hardware column always mean the same thing.

Each metric: id (the V&V plan test it belongs to), what it measures, unit,
target from the requirements, and which direction is better.
"""
import csv
import json
import statistics

import numpy as np

# id: (label, unit, target, better)   better = 'low' (smaller is better) or 'high'
METRICS = {
    'V3.1_age_p95':      ('State age at the station, 95th percentile', 'ms', 50.0, 'low'),
    'V4.2_rms_static':   ('Formation RMS in a 10 s hold, static shapes', 'cm', 5.0, 'low'),
    'V4.2_rms_rotating': ('Formation RMS in a hold, rotating square', 'cm', 5.0, 'low'),
    'V5.1_plan':         ('Planning time per transition, worst', 'ms', 100.0, 'low'),
    'V5.3_spread':       ('Arrival spread, worst transition', 's', 0.5, 'low'),
    'T_transition':      ('Time to all within 10 cm, mean per transition', 's', None, 'low'),
    'V6.1_min_dist':     ('Closest pair, ellipsoid distance (estimate)', '', 1.0, 'high'),
    'V6.1_min_true':     ('Closest pair, ellipsoid distance (true, sim only)', '', 1.0, 'high'),
    'R2_rate':           ('Telemetry rate per drone, lowest drone', 'Hz', 20.0, 'high'),
    'N1_cbf_solve':      ('CBF solve time, worst', 'ms', 25.0, 'low'),
    'V1.4_jitter':       ('Hover jitter, worst axis (30 s)', 'mm', 20.0, 'low'),
    'V6.3_detect':       ('Fault detection delay after injection', 's', None, 'low'),
    'V6.4_land_ms':      ('Land-all command after detection', 'ms', 300.0, 'low'),
}


def load(summary_path):
    return json.load(open(summary_path))


def from_summary(s):
    """Per-run metric values from one run summary (any sequence)."""
    out = {}
    out['V3.1_age_p95'] = s['telemetry_age_ms']['p95']
    steps = s.get('steps', [])
    static = [st['hold_rms_m'] for st in steps if st['hold_rms_m'] is not None and st['step'] != 'rotating_square']
    rot = [st['hold_rms_m'] for st in steps if st['hold_rms_m'] is not None and st['step'] == 'rotating_square']
    if static:
        out['V4.2_rms_static'] = 100 * max(static)
    if rot:
        out['V4.2_rms_rotating'] = 100 * max(rot)
    if steps:
        out['V5.1_plan'] = max(st['plan_ms'] for st in steps)
    if s.get('arrival_spread_max_s') is not None:
        out['V5.3_spread'] = s['arrival_spread_max_s']
    tts = [st['transition_time'] for st in steps if st['transition_time'] is not None]
    if tts:
        out['T_transition'] = float(np.mean(tts))
    if s['min_ellipsoid_metric_measured'] not in (None, float('inf')) and len(s['drones']) > 1:
        out['V6.1_min_dist'] = s['min_ellipsoid_metric_measured']
    if s.get('min_ellipsoid_metric_true') not in (None, float('inf')) and len(s['drones']) > 1:
        out['V6.1_min_true'] = s['min_ellipsoid_metric_true']
    rates = list(s['telemetry_rate_hz'].values())
    if rates:
        out['R2_rate'] = min(rates)
    if s.get('use_cbf') and s['cbf']['cycles']:
        out['N1_cbf_solve'] = s['cbf']['solve_ms_max']
    return out


def hover_jitter_mm(s):
    """Worst-axis standard deviation of position over the hold phase (hover runs)."""
    rows = [r for r in csv.DictReader(open(s['files']['csv'])) if r['phase'] == 'hold' and r['x']]
    worst = 0.0
    for n in s['drones']:
        p = np.array([[float(r[k]) for k in 'xyz'] for r in rows if r['drone'] == n])
        if len(p) > 10:
            worst = max(worst, float(1000 * p.std(axis=0).max()))
    return worst


def fault_metrics(s, injected_at):
    """Detection delay (s) and land command delay (ms) for a run with one injected fault."""
    if not s['safety_events']:
        return None
    ev = s['safety_events'][0]
    events = [json.loads(line) for line in open(s['files']['events'])]
    land = next((e for e in events if e['event'] == 'land_all'), {})
    return {'kind': ev.get('kind'), 'V6.3_detect': ev['t'] - injected_at, 'V6.4_land_ms': land.get('response_ms')}


def stats(values, better):
    v = [x for x in values if x is not None]
    if not v:
        return None
    return {'n': len(v), 'mean': statistics.fmean(v), 'std': statistics.pstdev(v) if len(v) > 1 else 0.0,
            'worst': max(v) if better == 'low' else min(v), 'best': min(v) if better == 'low' else max(v)}


def meets(value, metric_id):
    _, _, target, better = METRICS[metric_id]
    if target is None or value is None:
        return None
    return value <= target if better == 'low' else value >= target


def fmt(x, unit=''):
    if x is None:
        return '--'
    if abs(x) >= 100:
        return f'{x:.0f}'
    if abs(x) >= 10:
        return f'{x:.1f}'
    return f'{x:.2f}'
