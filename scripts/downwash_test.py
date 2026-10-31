"""Downwash experiment (M1, R5): find R_Z, the vertical keep-out.

Drone A hovers at 1.0 m. Drone B flies in at a vertical gap above A, holds
directly over A, and flies out again. This repeats for shrinking gaps. For each
gap the script measures how much A is pushed down (RMS and max z error of A
while B is overhead, compared with A's own hover before B arrives).

    python -m scripts.downwash_test --sim                       # simulator
    python -m scripts.downwash_test --real --only cf1 cf2       # ASKS "yes" before takeoff
    python -m scripts.downwash_test --sim --gaps 0.9 0.7 0.5 0.4 0.35

The run uses the normal mission loop with the CBF OFF (the CBF would refuse to
stack the drones) but with the safety monitor ON, so a gap below R_Z in
config/arena.py is refused before takeoff. Start with large gaps.

Result: logs/<stamp>_downwash_<sim|real>.csv / _summary.json / _result.csv and
a plot. Recommended R_Z = smallest gap where A's max z error stays under
--tol (default 5 cm), plus 5 cm margin.
"""
import argparse
import csv
import sys

import numpy as np

from config import arena
from gcs.keyboard import KeyWatcher
from gcs.mission import Mission, Step

A_POS = np.array([0.0, 0.0, 1.0])
SIDE = 0.8              # m, where B waits sideways between passes
HOLD_OVER = 4.0         # s with B overhead


def build_steps(gaps):
    def place(a, b):
        return lambda names, refs: np.array([a, b], dtype=float)
    steps = [Step('start', place(A_POS, A_POS + [SIDE, 0, gaps[0]]), False, 3.0)]
    for g in gaps:
        side = A_POS + [SIDE, 0, g]
        over = A_POS + [0, 0, g]
        steps += [Step(f'side {g:.2f}', place(A_POS, side), False, 2.0),
                  Step(f'over {g:.2f}', place(A_POS, over), False, HOLD_OVER),
                  Step(f'back {g:.2f}', place(A_POS, side), False, 1.0)]
    return steps


def analyse(csv_path, names, gaps, tol):
    rows = list(csv.DictReader(open(csv_path)))
    a = names[0]

    def z_err(step):
        z = [float(r['z']) - A_POS[2] for r in rows if r['drone'] == a and r['step'] == step and r['phase'] == 'hold'
             and r['z']]
        return np.array(z)
    base = z_err('start')
    base_mean = float(np.mean(base)) if len(base) else 0.0
    out = []
    for g in gaps:
        e = z_err(f'over {g:.2f}') - base_mean
        if len(e) == 0:
            out.append((g, None, None))
            continue
        out.append((g, float(np.sqrt(np.mean(e ** 2))), float(np.max(np.abs(e)))))
    ok = [g for g, rms, mx in out if mx is not None and mx < tol]
    bad = [g for g, rms, mx in out if mx is not None and mx >= tol]
    smallest_ok = min([g for g in ok if not bad or g > max(bad)], default=None)
    return out, smallest_ok


def main():
    ap = argparse.ArgumentParser()
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument('--sim', action='store_true')
    mode.add_argument('--real', action='store_true')
    ap.add_argument('--only', nargs=2, default=['cf1', 'cf2'], help='lower drone A, upper drone B')
    ap.add_argument('--gaps', nargs='*', type=float, default=[0.9, 0.7, 0.55, 0.45, 0.35])
    ap.add_argument('--tol', type=float, default=0.05, help='allowed z error of the lower drone [m]')
    args = ap.parse_args()
    gaps = sorted(args.gaps, reverse=True)
    if min(gaps) < arena.R_Z:
        sys.exit(f'Smallest gap {min(gaps)} m is inside R_Z = {arena.R_Z} m; the safety monitor would stop it.')

    if args.sim:
        from sim.sim_swarm import SimSwarm
        backend = SimSwarm(names=args.only, starts=[(0.0, 0.0, 0.0), (SIDE, 0.0, 0.0)])
    else:
        from gcs.swarm_manager import CrazyflieSwarm
        backend = CrazyflieSwarm()

    def confirm(names):
        print(f'\nDOWNWASH TEST with {names}: {names[1]} will hover {gaps} m above {names[0]}.')
        print(f'Put {names[0]} on the origin and {names[1]} {SIDE} m to its +x side. SPACE = land all.')
        return input('Type yes to take off: ').strip().lower() == 'yes'

    keys = KeyWatcher() if args.real else None
    mission = Mission(backend, args.only, use_cbf=False, tag=f"downwash_{'real' if args.real else 'sim'}",
                      keys=keys, confirm=confirm)
    if keys:
        with keys:
            s = mission.run(build_steps(gaps))
    else:
        s = mission.run(build_steps(gaps))
    print(f"\noutcome: {s['outcome']}")

    res, smallest_ok = analyse(s['files']['csv'], args.only, gaps, args.tol)
    out = s['files']['csv'][:-4] + '_result.csv'
    with open(out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['gap_m', 'z_rms_m', 'z_max_m'])
        for g, rms, mx in res:
            w.writerow([g, '' if rms is None else f'{rms:.4f}', '' if mx is None else f'{mx:.4f}'])
    print(f"\n{'gap':>6} {'A z RMS':>9} {'A z max':>9}")
    for g, rms, mx in res:
        print(f"{g:6.2f} {'--' if rms is None else f'{100 * rms:6.1f} cm':>9} {'--' if mx is None else f'{100 * mx:6.1f} cm':>9}")
    if smallest_ok is not None:
        print(f'\nSmallest safe gap (max error < {100 * args.tol:.0f} cm): {smallest_ok:.2f} m'
              f'  ->  recommended R_Z = {smallest_ok + 0.05:.2f} m (set it in config/arena.py)')
    else:
        print('\nNo gap was safe. Use larger gaps.')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        gs = [g for g, r, m in res if m is not None]
        fig, ax = plt.subplots(figsize=(6, 4))
        ax.plot(gs, [100 * r for g, r, m in res if m is not None], 'o-', label='RMS')
        ax.plot(gs, [100 * m for g, r, m in res if m is not None], 's-', label='max')
        ax.axhline(100 * args.tol, ls='--', color='grey', label='tolerance')
        ax.set_xlabel('vertical gap to the drone above [m]')
        ax.set_ylabel('z error of the lower drone [cm]')
        ax.invert_xaxis()
        ax.grid(alpha=0.3)
        ax.legend()
        fig.savefig(out[:-4] + '.png', dpi=150, bbox_inches='tight')
        print(f'Plot: {out[:-4]}.png')
    except Exception as e:
        print(f'(no plot: {e})')


if __name__ == '__main__':
    main()
