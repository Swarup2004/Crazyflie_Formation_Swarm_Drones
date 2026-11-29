"""Land drones that are still in the air after a script stopped, for example when a radio
link dropped and the land command never reached a drone (9 Nov 2026: cf2 was left hovering).

    python -m scripts.land_now cf2              # one drone
    python -m scripts.land_now cf1 cf2 cf3      # several

It reconnects, prints where each drone is, and sends nothing until you type yes. Then it
lands each drone where it is. Ctrl+C during the landing cuts the motors of every drone.
Writes a CSV to logs/.
"""
import argparse
import csv
import sys
import time

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

from config import arena, drones
from scripts import cf_common as dc

LAND_TIME = 3.5     # s
FLOOR_Z = 0.02      # m


def connect(name, tries=15):
    for i in range(1, tries + 1):
        try:
            print(f'Connecting to {name}, try {i}...', flush=True)
            scf = SyncCrazyflie(drones.URIS.get(name, name), cf=Crazyflie(rw_cache=dc.CACHE_DIR))
            scf.open_link()
            return scf
        except Exception as e:
            print(f'  no link: {str(e)[:70]}', flush=True)
            time.sleep(0.5)
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('names', nargs='+', help='drone names from config/drones.py, e.g. cf2')
    args = ap.parse_args()
    cflib.crtp.init_drivers()
    links, rows = {}, []

    def note(label):
        for n, scf in links.items():
            p, v = dc.current_position(scf), dc.battery_voltage(scf)
            rows.append((time.time(), n, label, *p, v))
            print(f'{n} {label}: x={p[0]:+.2f} y={p[1]:+.2f} z={p[2]:+.2f} battery {v:.2f} V', flush=True)

    try:
        for n in args.names:
            scf = connect(n)
            if scf is None:
                print(f'Could not reach {n}. Check the radio is plugged straight into the laptop.')
            else:
                links[n] = scf
        if not links:
            sys.exit('No drone reached. Nothing sent.')
        note('before')
        if input(f'Type yes to land {list(links)} where they are: ').strip().lower() != 'yes':
            sys.exit('Nothing sent.')
        try:
            for scf in links.values():
                scf.cf.commander.send_notify_setpoint_stop()
            for _ in range(3):
                for scf in links.values():
                    scf.cf.high_level_commander.land(FLOOR_Z, LAND_TIME, yaw=arena.NOSE_YAW_RAD)
                time.sleep(0.1)
            print('Land command sent. Ctrl+C now cuts the motors.', flush=True)
            t0 = time.time()
            while time.time() - t0 < LAND_TIME + 1.0:
                note('landing')
                time.sleep(0.5)
            note('after')
            for scf in links.values():
                scf.cf.high_level_commander.stop()
        except KeyboardInterrupt:
            for scf in links.values():
                scf.cf.supervisor.send_emergency_stop()
            print('EMERGENCY STOP: motors cut')
    finally:
        if rows:
            out = dc.log_path('land_now')
            with open(out, 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['time', 'drone', 'label', 'x', 'y', 'z', 'vbat'])
                w.writerows(rows)
            print(f'Log: {out}')
        for scf in links.values():
            scf.close_link()


if __name__ == '__main__':
    main()
