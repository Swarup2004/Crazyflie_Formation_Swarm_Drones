"""Read each drone's charging state and battery over the radio. Nothing moves.

    python -m scripts.charge_check            # all drones in config/drones.py
    python -m scripts.charge_check cf2 cf3    # only these

pm.state: 0 = on battery, 1 = charging, 2 = charged (full), 3 = low power.
While a drone is on the charger its voltage reads high, so the number to trust for flying
is the one swarm_check shows after it is unplugged (about 4.1 V for a full show).
"""
import sys

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

from config import drones
from scripts import cf_common as dc

STATES = {0: 'on battery', 1: 'CHARGING', 2: 'FULL', 3: 'LOW POWER'}


def main():
    names = sys.argv[1:] or list(drones.URIS)
    cflib.crtp.init_drivers()
    for name in names:
        uri = drones.URIS.get(name, name)
        try:
            with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
                v = dc.read_once(scf, ['pm.vbat', 'pm.state'])
                state = int(v['pm.state'])
                print(f'{name:4s}  {v["pm.vbat"]:.2f} V  {STATES.get(state, state)}')
        except Exception as e:  # noqa: BLE001
            print(f'{name:4s}  not reachable ({e})')


if __name__ == '__main__':
    main()
