"""Compare real runs with the simulation reference (right side of the V-model).

    python -m scripts.compare_to_reference --scenario show_cbf logs/*_show_real_cbf_summary.json
    python -m scripts.compare_to_reference --scenario hover logs/*_hover_real_cbf_summary.json
    python -m scripts.compare_to_reference --scenario show_cbf --fault link logs/<run>_summary.json

For every metric: target, simulation (mean, worst), hardware (mean, worst), the
difference of the means, whether the hardware worst still meets the target, and
whether it stays inside the simulated range. Writes a markdown table and a CSV
to logs/.

Reading the result:
  meets target = the requirement is verified on hardware
  outside sim  = hardware is worse than every simulated run: the simulator
                 (or the model behind it) is too optimistic there; explain why
"""
import argparse
import csv
import json
import os
import sys

from scripts import cf_common as dc
from scripts import vv_metrics as vm

REF = os.path.join(dc.ROOT, 'docs', 'figures', 'sim_reference.json')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('summaries', nargs='+', help='run summary JSON files (hardware or ground)')
    ap.add_argument('--scenario', required=True, help='hover, show_cbf, show_base, sync, cross_cbf')
    ap.add_argument('--fault', default=None, help='link, battery, flyaway, jump (runs with one injected fault)')
    ap.add_argument('--fault-at', type=float, default=20.0, help='injection time used in the runs [s]')
    args = ap.parse_args()

    ref = json.load(open(REF))
    if args.scenario not in ref['scenarios']:
        sys.exit(f"unknown scenario {args.scenario}; choose from {list(ref['scenarios'])}")
    sim = dict(ref['scenarios'][args.scenario]['metrics'])
    if args.fault:
        sim.update(ref['faults'][args.fault]['metrics'])

    runs = [vm.load(p) for p in args.summaries]
    if not args.fault:
        stopped = [p for p, s in zip(args.summaries, runs) if s['outcome'] != 'completed']
        for p in stopped:
            print(f'(skipped, run did not complete: {os.path.basename(p)})')
        runs = [s for s in runs if s['outcome'] == 'completed']
        if not runs:
            sys.exit('No completed runs to compare.')
    else:
        sim = {k: v for k, v in sim.items() if k in ('V6.3_detect', 'V6.4_land_ms')}
    per = {}
    for s in runs:
        if args.fault:
            fm = vm.fault_metrics(s, args.fault_at) or {}
            vals = {k: fm.get(k) for k in ('V6.3_detect', 'V6.4_land_ms')}
        else:
            vals = vm.from_summary(s)
            if args.scenario == 'hover':
                vals['V1.4_jitter'] = vm.hover_jitter_mm(s)
        for k, v in vals.items():
            per.setdefault(k, []).append(v)

    rows = []
    for mid, (label, unit, target, better) in vm.METRICS.items():
        if mid not in sim and mid not in per:
            continue
        rs = sim.get(mid)
        hs = vm.stats(per.get(mid, []), better)
        if rs is None and hs is None:
            continue
        meets = vm.meets(hs['worst'], mid) if hs else None
        lo, hi = (rs['best'], rs['worst']) if rs else (None, None)
        outside = None
        if rs and hs:
            outside = hs['worst'] > rs['worst'] if better == 'low' else hs['worst'] < rs['worst']
        rows.append({
            'test': mid.split('_')[0], 'metric': label, 'unit': unit,
            'target': '' if target is None else f"{'<=' if better == 'low' else '>='} {vm.fmt(target)}",
            'sim_mean': vm.fmt(rs['mean']) if rs else '--', 'sim_worst': vm.fmt(rs['worst']) if rs else '--',
            'hw_mean': vm.fmt(hs['mean']) if hs else '--', 'hw_worst': vm.fmt(hs['worst']) if hs else '--',
            'diff_mean': vm.fmt(hs['mean'] - rs['mean']) if (rs and hs) else '--',
            'meets_target': '--' if meets is None else ('yes' if meets else 'NO'),
            'vs_sim': '--' if outside is None else ('outside sim range' if outside else 'within sim range'),
            'n_hw': hs['n'] if hs else 0})

    md = [f"Comparison with the simulation reference: scenario {args.scenario}"
          + (f", fault {args.fault}" if args.fault else '') + f", {len(runs)} run(s)", '',
          '| Test | Metric | Target | Sim mean | Sim worst | HW mean | HW worst | HW minus sim (mean) | Meets target | vs simulation |',
          '|---|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        u = f" {r['unit']}" if r['unit'] else ''
        md.append(f"| {r['test']} | {r['metric']} | {r['target']}{u} | {r['sim_mean']} | {r['sim_worst']} | "
                  f"{r['hw_mean']} | {r['hw_worst']} | {r['diff_mean']} | {r['meets_target']} | {r['vs_sim']} |")
    text = '\n'.join(md)
    print(text)
    out = dc.log_path(f"compare_{args.scenario}" + (f"_{args.fault}" if args.fault else ''), 'md')
    with open(out, 'w') as f:
        f.write(text + '\n')
    with open(out[:-3] + '.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f'\nSaved: {out}\n       {out[:-3]}.csv')


if __name__ == '__main__':
    main()
