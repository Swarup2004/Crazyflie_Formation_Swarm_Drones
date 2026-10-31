"""Map the usable flight volume W (R1): carry ONE drone by hand slowly through
the arena (low, middle and high, along the walls and through the centre) while
this records its position and how many base stations it uses. No flying.

    python -m scripts.lh_volume_map --uri cf1 --seconds 180
    python -m scripts.lh_volume_map --plot logs/<stamp>_lh_volume_cf1.csv   # plot an old recording

Writes logs/<stamp>_lh_volume_<drone>.csv and a PNG with a top view and a side
view, coloured by the number of base stations in use, plus the box in which
every sample saw at least 2 base stations.
"""
import argparse
import csv
import time

import numpy as np
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.syncLogger import SyncLogger

from config import arena
from scripts import cf_common as dc


def record(uri, seconds):
    path = dc.log_path(f"lh_volume_{uri.rsplit('/', 1)[-1] if '/' in uri else uri}")
    with SyncCrazyflie(uri, cf=Crazyflie(rw_cache=dc.CACHE_DIR)) as scf:
        dc.reset_and_wait_for_estimator(scf)
        conf = LogConfig(name='vol', period_in_ms=100)
        for v in ('stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z'):
            conf.add_variable(v, 'float')
        conf.add_variable('lighthouse.bsActive', 'uint16_t')
        print(f'Recording {seconds:.0f} s. Walk slowly; keep the deck facing up. Ctrl+C stops early.')
        t0 = time.time()
        with open(path, 'w', newline='') as f, SyncLogger(scf, conf) as logger:
            w = csv.writer(f)
            w.writerow(['t', 'x', 'y', 'z', 'n_bs', 'bs_mask'])
            try:
                for _, d, _ in logger:
                    mask = int(d['lighthouse.bsActive'])
                    n = bin(mask).count('1')
                    w.writerow([f'{time.time() - t0:.2f}', f"{d['stateEstimate.x']:.3f}",
                                f"{d['stateEstimate.y']:.3f}", f"{d['stateEstimate.z']:.3f}", n, mask])
                    if time.time() - t0 > seconds:
                        break
            except KeyboardInterrupt:
                print('stopped')
    return path


def plot(path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    d = np.genfromtxt(path, delimiter=',', names=True)
    good = d[d['n_bs'] >= arena.MIN_BASE_STATIONS]
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.8))
    for a, (u, v, lu, lv) in zip(ax, [('x', 'y', 'x [m]', 'y [m]'), ('x', 'z', 'x [m]', 'z [m]')]):
        sc = a.scatter(d[u], d[v], c=d['n_bs'], cmap='viridis', vmin=0, vmax=4, s=6)
        a.set_xlabel(lu)
        a.set_ylabel(lv)
        a.set_aspect('equal')
        a.grid(alpha=0.3)
        lo, hi = arena.ARENA_MIN, arena.ARENA_MAX
        iu, iv = 'xyz'.index(u), 'xyz'.index(v)
        a.add_patch(plt.Rectangle((lo[iu], lo[iv]), hi[iu] - lo[iu], hi[iv] - lo[iv], fill=False, ls='--',
                                  color='grey', label='arena'))
    fig.colorbar(sc, ax=ax, label='base stations in use')
    ax[0].set_title('Top view')
    ax[1].set_title('Side view')
    out = path[:-4] + '.png'
    fig.savefig(out, dpi=150, bbox_inches='tight')
    print(f'{len(d)} samples, {100 * len(good) / max(1, len(d)):.0f} % with >= {arena.MIN_BASE_STATIONS} base stations')
    if len(good):
        print('Box covered with >= 2 base stations (from the samples): '
              f"x {good['x'].min():+.2f}..{good['x'].max():+.2f}, y {good['y'].min():+.2f}..{good['y'].max():+.2f},"
              f" z {good['z'].min():+.2f}..{good['z'].max():+.2f} m")
    print(f'Plot: {out}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--uri', default=None, help='drone name or URI (default: scan)')
    ap.add_argument('--seconds', type=float, default=180)
    ap.add_argument('--plot', default=None, help='only plot this CSV')
    args = ap.parse_args()
    if args.plot:
        plot(args.plot)
        return
    plot(record(dc.find_uri(args.uri), args.seconds))


if __name__ == '__main__':
    main()
