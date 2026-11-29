"""Supervisory safety monitor (FR6, R6). Runs every control cycle on the MEASURED
states from the state server, independent of the planner and the CBF.

Checks: ellipsoid separation for every pair, geofence, link timeout, battery
under load, position jumps (a broken estimate), tracking error (a drone that
does not follow its setpoint) and Lighthouse loss (no base station in use). The E-stop keys are handled
by gcs/keyboard.py and end up in the same land-all path.

Response:
  separation breach  -> hover all (freeze the references), then land all
  everything else    -> land all
"""
from dataclasses import dataclass

import numpy as np

from config import arena

HOVER = 'hover_then_land'
LAND = 'land_all'


@dataclass
class Violation:
    kind: str          # separation, geofence, link, battery, jump, estop
    drones: tuple
    value: float
    detail: str
    action: str


def ellipsoid_metric(p_i, p_j, r_xy=None, r_z=None):
    """||E^-1 (p_i - p_j)||, E = diag(r_xy, r_xy, r_z). Below 1 = inside the keep-out."""
    r_xy = arena.R_XY if r_xy is None else r_xy
    r_z = arena.R_Z if r_z is None else r_z
    d = (np.asarray(p_i) - np.asarray(p_j)) / np.array([r_xy, r_xy, r_z])
    return float(np.linalg.norm(d))


def min_metric(positions, names):
    """(smallest pair metric, pair) over all pairs."""
    best, pair = float('inf'), None
    for a in range(len(names)):
        for b in range(a + 1, len(names)):
            m = ellipsoid_metric(positions[a], positions[b])
            if m < best:
                best, pair = m, (names[a], names[b])
    return best, pair


class SafetyMonitor:
    def __init__(self, low_battery_samples=10, track_samples=6):
        self.track_samples = track_samples               # 6 x 50 ms = 0.3 s
        self._track_count = {}
        self._nobs_count = {}
        self.lo = np.array(arena.fence_min())
        self.hi = np.array(arena.fence_max())
        # Being low is not a hazard (takeoff and landing pass through it), so the
        # monitor only fences the floor itself. The CBF still keeps references above lo.
        self.lo[2] = -0.1
        self.low_battery_samples = low_battery_samples   # 10 x 50 ms: ignore short sags
        self._low_count = {}

    def check(self, snap, now, names, check_fence=True, setpoints=None):
        """snap: {name: DroneState}. names: drones that are flying. setpoints: {name: xyz}
        streamed last cycle (None during takeoff / landing). Returns violations."""
        out = []
        pos = {}
        for n in names:
            s = snap[n]
            age = s.age(now)
            if not s.connected or age > arena.LINK_TIMEOUT:
                out.append(Violation('link', (n,), age, f'{n}: no telemetry for {age * 1000:.0f} ms', LAND))
                continue
            pos[n] = s.pos
            if check_fence and (np.any(s.pos < self.lo) or np.any(s.pos > self.hi)):
                out.append(Violation('geofence', (n,), 0.0,
                                     f'{n}: outside the geofence at {np.round(s.pos, 2).tolist()}', LAND))
            if s.jump() > arena.MAX_JUMP:
                out.append(Violation('jump', (n,), s.jump(), f'{n}: position jumped {s.jump():.2f} m', LAND))
            # No Lighthouse base station in use: the onboard estimate now runs on the IMU
            # alone and drifts within a second or two.
            if s.n_bs is not None:
                self._nobs_count[n] = self._nobs_count.get(n, 0) + 1 if s.n_bs == 0 else 0
                if self._nobs_count[n] * arena.TELEMETRY_PERIOD_MS / 1000 >= arena.LH_LOST_TIME:
                    out.append(Violation('lighthouse', (n,), 0, f'{n}: no Lighthouse base station in use', LAND))
            # A drone far from its setpoint is not following commands (flyaway, damaged
            # propeller, controller fault). The CBF works on setpoints, so it cannot see
            # this drone: land everyone.
            if setpoints is not None and n in setpoints:
                err = float(np.linalg.norm(s.pos - np.asarray(setpoints[n])))
                self._track_count[n] = self._track_count.get(n, 0) + 1 if err > arena.TRACK_ERR_MAX else 0
                if self._track_count[n] >= self.track_samples:
                    out.append(Violation('tracking', (n,), err,
                                         f'{n}: {err:.2f} m from its setpoint, not following commands', LAND))
            if s.vbat is not None:
                low = getattr(arena, 'BATTERY_CHECKS', True) and s.vbat < arena.VBAT_FLIGHT_MIN
                self._low_count[n] = self._low_count.get(n, 0) + 1 if low else 0
                if self._low_count[n] >= self.low_battery_samples:
                    out.append(Violation('battery', (n,), s.vbat, f'{n}: battery {s.vbat:.2f} V', LAND))
        flying = [n for n in names if n in pos]
        for a in range(len(flying)):
            for b in range(a + 1, len(flying)):
                m = ellipsoid_metric(pos[flying[a]], pos[flying[b]])
                if m < 1.0:
                    out.append(Violation('separation', (flying[a], flying[b]), m,
                                         f'{flying[a]}-{flying[b]}: ellipsoid distance {m:.2f} < 1', HOVER))
        return out
