"""Lighthouse trajectory demo: take off, move right, move left, return to the
start point and land - all using the Lighthouse position estimate.
Needs two base stations by default (--min-bs 1 allows one). Asks for a typed yes first.

    python -m scripts.fly_one                      # defaults: 0.5 m height, 0.3 m sideways
    python -m scripts.fly_one --height 0.5 --dist 0.4
    python -m scripts.fly_one --square             # also fly a small square before landing

Ctrl+C at any time -> the drone lands where it is.
If the position estimate leaves a safety box around the start point, or jumps
(e.g. the base station gets bumped), it also lands.

Directions use the world frame: +y is forward along the nose and +x is the drone's right,
so RIGHT/LEFT are the drone's right/left seen from behind it. Start with the nose along +y.
"""
import argparse
import math
import sys
import threading
import time

from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

from config import arena
from scripts import cf_common as dc
from scripts.flight_log import FlightLog

SPEED = 0.25         # m/s, slow: single, low base station
MIN_VBAT = 3.7       # V at rest; below this, don't take off
FENCE_XY = 1.0       # m from start point
FENCE_Z = 1.5        # m above start point
MAX_JUMP = 0.25      # m between two 100 ms position samples


class Abort(Exception):
    pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--uri', default=None, help='Crazyflie URI (default: scan)')
    ap.add_argument('--height', type=float, default=0.5, help='flight height above start [m]')
    ap.add_argument('--dist', type=float, default=0.3, help='sideways distance [m]')
    ap.add_argument('--square', action='store_true', help='also fly a square before landing')
    ap.add_argument('--min-bs', type=int, default=2, help='base stations required to fly')
    args = ap.parse_args()
    if args.dist > FENCE_XY - 0.2 or args.height > FENCE_Z - 0.3:
        sys.exit(f'Keep --dist <= {FENCE_XY - 0.2:.1f} and --height <= {FENCE_Z - 0.3:.1f}')

    uri = dc.find_uri(args.uri)
    with SyncCrazyflie(uri, cf=Crazyflie(rw_cache=dc.CACHE_DIR)) as scf:
        cf = scf.cf
        print(f'Connected to {uri}')

        # ---- Pre-flight checks -------------------------------------------------
        if not (dc.has_param(cf, 'deck.bcLighthouse4')
                and int(cf.param.get_value('deck.bcLighthouse4')) == 1):
            sys.exit('ABORT: Lighthouse deck not detected.')

        vbat = dc.battery_voltage(scf)
        if vbat is not None:
            print(f'Battery: {vbat:.2f} V')
            if vbat < MIN_VBAT:
                sys.exit(f'ABORT: battery too low ({vbat:.2f} V < {MIN_VBAT} V). Swap the battery.')

        st = dc.lighthouse_status(scf)
        print('Lighthouse status:')
        dc.print_lighthouse_status(st)
        if len(st['active']) < args.min_bs:
            sys.exit(f"ABORT: need {args.min_bs} base stations, have {len(st['active'])}.")

        if not dc.reset_and_wait_for_estimator(scf):
            sys.exit('ABORT: position estimate not stable.')

        x0, y0, z0 = dc.current_position(scf)
        print(f'Start position: x={x0:+.3f} y={y0:+.3f} z={z0:+.3f}')
        if abs(z0) > 0.4 or abs(x0) > 3.0 or abs(y0) > 3.0 or any(map(math.isnan, (x0, y0, z0))):
            sys.exit('ABORT: start position makes no sense for a drone sitting on the floor near the origin.\n'
                     '       The position estimate is broken. Power-cycle the Crazyflie (off/on),\n'
                     '       put it at the start spot and run again.')
        h = z0 + args.height
        if input(f'\nFly up to {args.height:.2f} m, {args.dist:.2f} m right and left? Type yes to fly: ').strip().lower() != 'yes':
            sys.exit('Nothing flown.')

        # ---- Logging + geofence -----------------------------------------------
        # Records time, Lighthouse position and the planned setpoint (flight_log.py)
        flog = FlightLog(cf, uri.rsplit('/', 1)[-1], (x0, y0, z0), params=vars(args))
        track = flog.positions
        fence_hit = threading.Event()

        def on_pos(x, y, z):
            # A jump between two 100 ms samples means the estimate is broken
            # (e.g. the base station was bumped), not that the drone moved.
            jumped = len(track) > 1 and math.dist(track[-2], (x, y, z)) > MAX_JUMP
            if jumped or math.hypot(x - x0, y - y0) > FENCE_XY or z - z0 > FENCE_Z:
                fence_hit.set()

        flog.listeners.append(on_pos)
        flog.start()

        def wait(seconds):
            if fence_hit.wait(seconds):
                raise Abort('position left the safety box or jumped')

        def go(target, current, label):
            dur = max(1.5, math.dist(target, current) / SPEED)
            print(f'-> {label:<16} x={target[0]:+.2f} y={target[1]:+.2f} z={target[2]:.2f}  ({dur:.1f}s)')
            flog.mark(label, target)
            hl.go_to(*target, yaw=arena.NOSE_YAW_RAD, duration_s=dur, relative=False)
            wait(dur + 0.5)
            return target

        # ---- Flight -------------------------------------------------------------
        if dc.has_param(cf, 'commander.enHighLevel'):
            cf.param.set_value('commander.enHighLevel', '1')
        cf.supervisor.send_arming_request(True)
        time.sleep(1.0)

        hl = cf.high_level_commander
        try:
            print(f'-> take off to {args.height:.2f} m')
            flog.mark('takeoff', (x0, y0, h))
            hl.takeoff(h, 2.0, yaw=arena.NOSE_YAW_RAD)
            wait(2.5)
            pos = (x0, y0, h)
            pos = go((x0 + args.dist, y0, h), pos, 'RIGHT')
            pos = go((x0 - args.dist, y0, h), pos, 'LEFT')
            pos = go((x0, y0, h), pos, 'back to centre')
            if args.square:
                d = args.dist
                for label, (dx, dy) in [('square: forward', (0, d)), ('square: left', (-d, d)),
                                        ('square: back', (-d, 0)), ('square: home', (0, 0))]:
                    pos = go((x0 + dx, y0 + dy, h), pos, label)
            print('-> land at start point')
            flog.mark('land', (x0, y0, z0))
            hl.land(z0, 2.5, yaw=arena.NOSE_YAW_RAD)
            time.sleep(3.0)
        except BaseException as e:  # Ctrl+C, geofence, or any error: land, don't drop
            print(f'\n!! {type(e).__name__}: {e} -> landing now  (Ctrl+C AGAIN = cut motors)')
            try:
                flog.mark('abort-land', (track[-1][0], track[-1][1], z0) if track else (x0, y0, z0))
                hl.land(z0, 2.5, yaw=arena.NOSE_YAW_RAD)
                time.sleep(3.0)
            except KeyboardInterrupt:
                # Second Ctrl+C: the landing itself looks wrong -> drop it. From < 1 m
                # a Crazyflie survives a drop much better than a crash into something.
                cf.supervisor.send_emergency_stop()
                print('!! EMERGENCY STOP: motors cut')
            raise
        finally:
            hl.stop()
            cf.supervisor.send_arming_request(False)
            time.sleep(0.3)  # last samples
            flog.stop()
            if track:
                xe, ye, ze = track[-1]
                print(f'\nLanded at x={xe:+.3f} y={ye:+.3f} z={ze:+.3f}')
                print(f'Distance from start point: {math.hypot(xe - x0, ye - y0) * 100:.1f} cm')
                print(f'Trajectory saved to {flog.save()}')


if __name__ == '__main__':
    try:
        main()
    except (Abort, KeyboardInterrupt):
        sys.exit(1)
