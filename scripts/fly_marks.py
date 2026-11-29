"""Calibration check in the air: one drone flies to 4 floor marks, dips low over
each one so you can compare it with the tape by eye, and lands at the centre.
Targets are absolute world coordinates, so a wrong calibration shows up as the
drone being over the wrong mark.

    python -m scripts.fly_marks --plan              # print the route, no radio
    python -m scripts.fly_marks                     # cf1, asks for a typed yes

Put the drone on the centre mark with the nose along +y. Ctrl+C lands, a second
Ctrl+C cuts the motors. Every run writes a CSV to logs/.
"""
import argparse
import math
import sys
import threading
import time

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

from config import arena, drones
from scripts import cf_common as dc
from scripts.flight_log import FlightLog

# World (x, y), which is also how the floor marks are named since 9 Nov.
MARKS = [(0.5, 0.5), (-0.5, 0.5), (-0.5, -0.5), (0.5, -0.5)]
SPEED = 0.25           # m/s
DIP_HEIGHT = 0.20      # m above the start spot, while over a mark
HOLD = 3.0             # s over each mark
START_RADIUS = 0.15    # m, the start must be this close to the centre mark


class Abort(Exception):
    pass


def tape(x, y):
    return f'mark ({x:+.1f}, {y:+.1f})'


def check_plan(height):
    lo, hi = arena.fence_min(), arena.fence_max()
    for x, y in MARKS + [(0.0, 0.0)]:
        if not (lo[0] < x < hi[0] and lo[1] < y < hi[1]):
            sys.exit(f'ABORT: mark ({x}, {y}) is outside the geofence.')
    if height >= hi[2]:
        sys.exit(f'ABORT: height {height} m is above the geofence.')


def print_plan(height):
    print(f'Take off from the centre mark to {height:.2f} m, then:')
    for i, (x, y) in enumerate(MARKS, 1):
        print(f'  {i}. {tape(x, y)}, dip to {DIP_HEIGHT:.2f} m for {HOLD:.0f} s')
    print('  Back to the centre mark and land.')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--uri', default='cf1', help='drone name or URI')
    ap.add_argument('--height', type=float, default=arena.TAKEOFF_HEIGHT, help='travel height above the start [m]')
    ap.add_argument('--plan', action='store_true', help='only print the route')
    args = ap.parse_args()

    check_plan(args.height)
    print_plan(args.height)
    if args.plan:
        return

    uri = drones.URIS.get(args.uri, args.uri)
    cflib.crtp.init_drivers()
    with SyncCrazyflie(uri, cf=Crazyflie(rw_cache=dc.CACHE_DIR)) as scf:
        cf = scf.cf
        print(f'\nConnected to {uri}')

        # ---- Pre-flight checks -------------------------------------------------
        if not (dc.has_param(cf, 'deck.bcLighthouse4') and int(cf.param.get_value('deck.bcLighthouse4')) == 1):
            sys.exit('ABORT: Lighthouse deck not detected.')
        vbat = dc.battery_voltage(scf)
        print(f'Battery: {vbat:.2f} V')
        if vbat < arena.VBAT_TAKEOFF_MIN:
            sys.exit(f'ABORT: battery too low ({vbat:.2f} V < {arena.VBAT_TAKEOFF_MIN} V). Swap the battery.')
        st = dc.lighthouse_status(scf)
        dc.print_lighthouse_status(st)
        if len(st['active']) < arena.MIN_BASE_STATIONS:
            sys.exit(f"ABORT: using base stations {st['active']}, need {arena.MIN_BASE_STATIONS}."
                     ' Stand clear of the line from the drone to each station.')
        if not dc.reset_and_wait_for_estimator(scf):
            sys.exit('ABORT: position estimate not stable.')
        x0, y0, z0 = dc.current_position(scf)
        print(f'Start position: x={x0:+.3f} y={y0:+.3f} z={z0:+.3f}')
        if any(map(math.isnan, (x0, y0, z0))) or math.hypot(x0, y0) > START_RADIUS or abs(z0) > 0.15:
            sys.exit(f'ABORT: the drone is not on the centre mark (must be within {START_RADIUS} m of the origin,'
                     ' on the floor).')

        if input('\nDrone on the centre mark, everyone clear? Type yes to fly: ').strip().lower() != 'yes':
            sys.exit('Not flying.')

        # ---- Logging and in-flight checks --------------------------------------
        flog = FlightLog(cf, uri.rsplit('/', 1)[-1], (x0, y0, z0), params=vars(args))
        track = flog.positions
        bad = threading.Event()
        why = []
        last = [time.time()]
        lo, hi = arena.fence_min(), arena.fence_max()

        def on_pos(x, y, z):
            last[0] = time.time()
            reason = None
            if len(track) > 1 and math.dist(track[-2], (x, y, z)) > arena.MAX_JUMP:
                reason = 'position jumped'
            elif not (lo[0] <= x <= hi[0] and lo[1] <= y <= hi[1] and z <= hi[2]):
                reason = f'left the geofence at ({x:.2f}, {y:.2f}, {z:.2f})'
            if reason and not bad.is_set():
                why.append(reason)
                bad.set()

        def wait(seconds):
            end = time.time() + seconds
            while time.time() < end:
                if bad.wait(0.05):
                    raise Abort(why[0])
                if time.time() - last[0] > arena.LINK_TIMEOUT:
                    raise Abort('telemetry stopped')

        flog.listeners.append(on_pos)
        flog.start()
        hl = cf.high_level_commander

        def go(target, current, label):
            dur = max(1.5, math.dist(target, current) / SPEED)
            print(f'-> {label:<22} x={target[0]:+.2f} y={target[1]:+.2f} z={target[2]:.2f}  ({dur:.1f} s)')
            flog.mark(label.replace(',', ' '), target)
            hl.go_to(*target, yaw=arena.NOSE_YAW_RAD, duration_s=dur, relative=False)
            wait(dur + 0.5)
            return target

        results = []
        if dc.has_param(cf, 'commander.enHighLevel'):
            cf.param.set_value('commander.enHighLevel', '1')
        cf.supervisor.send_arming_request(True)
        time.sleep(1.0)
        last[0] = time.time()

        # ---- Flight -------------------------------------------------------------
        try:
            h = z0 + args.height
            print(f'-> take off to {args.height:.2f} m')
            flog.mark('takeoff', (x0, y0, h))
            hl.takeoff(h, 2.5, yaw=arena.NOSE_YAW_RAD)
            wait(3.0)
            pos = (x0, y0, h)
            for i, (x, y) in enumerate(MARKS, 1):
                pos = go((x, y, h), pos, f'to mark {i}')
                pos = go((x, y, z0 + DIP_HEIGHT), pos, f'dip mark {i} {tape(x, y)}')
                n = len(track)
                wait(HOLD)
                got = track[n:]
                ex = sum(p[0] for p in got) / max(1, len(got))
                ey = sum(p[1] for p in got) / max(1, len(got))
                results.append((x, y, ex, ey))
                pos = go((x, y, h), pos, f'up from mark {i}')
            pos = go((0.0, 0.0, h), pos, 'back to centre')
            print('-> land')
            flog.mark('land', (0.0, 0.0, z0))
            hl.land(z0, 3.0, yaw=arena.NOSE_YAW_RAD)
            time.sleep(3.5)
        except BaseException as e:  # Ctrl+C, safety check or any error: land, do not drop
            print(f'\n!! {type(e).__name__}: {e} -> landing now  (Ctrl+C AGAIN = cut motors)')
            try:
                flog.mark('abort-land', (track[-1][0], track[-1][1], z0) if track else (x0, y0, z0))
                hl.land(z0, 3.0, yaw=arena.NOSE_YAW_RAD)
                time.sleep(3.5)
            except KeyboardInterrupt:
                cf.supervisor.send_emergency_stop()
                print('!! EMERGENCY STOP: motors cut')
            raise
        finally:
            hl.stop()
            cf.supervisor.send_arming_request(False)
            time.sleep(0.3)
            flog.stop()
            for x, y, ex, ey in results:
                print(f'{tape(x, y)}: drone reports x={ex:+.3f} y={ey:+.3f}, '
                      f'{math.hypot(ex - x, ey - y) * 100:.1f} cm from target')
            if track:
                print(f'Landed at x={track[-1][0]:+.3f} y={track[-1][1]:+.3f}')
            print(f'Log: {flog.save()}')


if __name__ == '__main__':
    try:
        main()
    except (Abort, KeyboardInterrupt):
        sys.exit(1)
