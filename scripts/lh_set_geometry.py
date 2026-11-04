"""Write the Lighthouse geometry of all 4 base stations to EVERY drone, so all
drones share one world frame (FR1, R1). No flying.

    python -m scripts.lh_set_geometry --dry-run     # only print what would be written
    python -m scripts.lh_set_geometry               # from config/lighthouse_system.yaml if it exists,
                                                    # otherwise from the poses in config/lighthouse.py
    python -m scripts.lh_set_geometry --file other.yaml --only cf1 cf2

The YAML file is what cfclient saves with "Save system config" (geometry and
calibration). Measured poses in config/lighthouse.py give geometry only; the
calibration data then comes from the base stations themselves.

After writing: python -m scripts.lh_check (each drone sees >= 2 base stations),
then python -m scripts.lh_calibrate verify (error at measured floor points).
"""
import argparse
import os
import sys
import threading

import numpy as np
import cflib.crtp
from cflib.crazyflie.mem import LighthouseBsGeometry
from cflib.localization import LighthouseConfigFileManager, LighthouseConfigWriter

from config import drones, lighthouse
from scripts import cf_common as dc
from scripts.lh_geometry_1bs import read_back_geos
from scripts.swarm_check import close_all, connect_all


def geos_from_config():
    geos = {}
    for bs in lighthouse.configured():
        g = LighthouseBsGeometry()
        g.origin = [float(v) for v in bs['position']]
        g.rotation_matrix = lighthouse.rotation_matrix(bs)
        g.valid = True
        geos[bs['channel'] - 1] = g
    return geos, {}


def load(path):
    if path and os.path.exists(path):
        geos, calibs, _ = LighthouseConfigFileManager.read(path)
        return {k: g for k, g in geos.items() if g.valid}, calibs, path
    geos, calibs = geos_from_config()
    return geos, calibs, 'config/lighthouse.py'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--file', default=os.path.join(dc.ROOT, lighthouse.SYSTEM_FILE))
    ap.add_argument('--only', nargs='*', default=None, help='drone names (default: all)')
    ap.add_argument('--dry-run', action='store_true')
    args = ap.parse_args()

    geos, calibs, source = load(args.file)
    if not geos:
        sys.exit('No base station geometry yet. Either save config/lighthouse_system.yaml from cfclient,'
                 ' or fill in the poses in config/lighthouse.py.')
    print(f'Geometry from {source}:')
    for k, g in sorted(geos.items()):
        yaw = np.degrees(np.arctan2(g.rotation_matrix[1][0], g.rotation_matrix[0][0]))
        tilt = np.degrees(-np.arcsin(np.clip(g.rotation_matrix[2][0], -1, 1)))
        print(f'  base station channel {k + 1}: position {np.round(g.origin, 3).tolist()} m,'
              f' faces {yaw:+.0f} deg, tilted {tilt:+.0f} deg down')
    if source == 'config/lighthouse.py' and lighthouse.planned_only():
        print('  WARNING: these are the PLANNED poses, not measured ones. Accuracy will only be as good as the'
              ' mounting matches the plan. Prefer the cfclient system config, or measure and update.')
    if len(geos) < 4:
        print(f'  NOTE: only {len(geos)} of 4 base stations have a pose.')
    if args.dry_run:
        return

    names = args.only or list(drones.URIS)
    cflib.crtp.init_drivers()
    links, _ = connect_all({n: drones.URIS[n] for n in names})
    try:
        for n in names:
            scf = links.get(n)
            if scf is None:
                print(f'{n}: not found, skipped')
                continue
            done = threading.Event()
            LighthouseConfigWriter(scf.cf).write_and_store_config(lambda ok: done.set(), geos=geos,
                                                                  calibs=calibs or None)
            done.wait(20)
            # The writer can report failure on firmware with fewer slots although our
            # slots were written (see CLAUDE.md of the hardware setup), so read back.
            stored = read_back_geos(scf.cf) or {}
            ok = all(k in stored and stored[k].valid and np.allclose(stored[k].origin, g.origin, atol=1e-3)
                     for k, g in geos.items())
            print(f"{n}: {'geometry written and verified' if ok else 'FAILED, run again'}")
    finally:
        close_all(links)


if __name__ == '__main__':
    main()
