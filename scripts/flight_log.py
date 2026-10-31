"""Records a flight: time, Lighthouse-estimated position and the PLANNED position
(the setpoint the drone's controller is steering to at that moment), plus the
waypoints the script commanded. Used by fly_one.py and swarm_hover.py.

Every flight is saved as logs/<date>_<time>_<drone>.csv plus a .json with the
start point, waypoints and script parameters.
"""
import json
import math
import time

from cflib.crazyflie.log import LogConfig

from scripts import cf_common as dc

EST = ('stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z')
SETPOINT = ('ctrltarget.x', 'ctrltarget.y', 'ctrltarget.z')


class FlightLog:
    def __init__(self, cf, drone, start, params=None, period_ms=100):
        self.cf = cf
        self.drone = drone
        self.start_pos = tuple(start)
        self.params = params or {}
        self.rows = []          # (t, x, y, z, sx, sy, sz, phase)
        self.positions = []     # (x, y, z) - for the scripts' safety checks
        self.waypoints = []     # (t, label, (x, y, z))
        self.listeners = []     # fn(x, y, z) called on every sample
        self.phase = 'ground'
        self._t0_fw = None
        self._t0_wall = time.time()
        self.has_setpoint = all(dc.has_log(cf, v) for v in SETPOINT)
        self.conf = LogConfig(name='flight', period_in_ms=period_ms)
        for v in EST + (SETPOINT if self.has_setpoint else ()):
            self.conf.add_variable(v, 'float')
        self.conf.data_received_cb.add_callback(self._on_data)

    def start(self):
        self.cf.log.add_config(self.conf)
        self.conf.start()

    def stop(self):
        try:
            self.conf.stop()
        except Exception:
            pass

    def now(self):
        return time.time() - self._t0_wall

    def mark(self, label, target):
        """Call right before commanding a move: the phase name and its target."""
        self.phase = label
        self.waypoints.append((round(self.now(), 3), label, [float(v) for v in target]))

    def _on_data(self, ts, d, _):
        if self._t0_fw is None:
            self._t0_fw = ts
            self._t0_wall = time.time()
        t = (ts - self._t0_fw) / 1000.0
        p = tuple(d[v] for v in EST)
        sp = tuple(d[v] for v in SETPOINT) if self.has_setpoint else (math.nan,) * 3
        self.rows.append((t, *p, *sp, self.phase))
        self.positions.append(p)
        for fn in self.listeners:
            fn(*p)

    def save(self):
        """Write logs/<date>_<time>_<drone>.csv and .json. Returns the CSV path, or None."""
        if not self.rows:
            return None
        csv_path = dc.log_path(self.drone)
        with open(csv_path, 'w') as f:
            f.write('t,x,y,z,sp_x,sp_y,sp_z,phase\n')
            for t, x, y, z, sx, sy, sz, ph in self.rows:
                f.write(f'{t:.3f},{x:.4f},{y:.4f},{z:.4f},{sx:.4f},{sy:.4f},{sz:.4f},{ph}\n')
        with open(csv_path[:-4] + '.json', 'w') as f:
            json.dump({'drone': self.drone, 'start': self.start_pos, 'params': self.params,
                       'waypoints': self.waypoints, 'has_setpoint': self.has_setpoint,
                       'saved': time.strftime('%Y-%m-%d_%H%M%S')}, f, indent=1)
        return csv_path
