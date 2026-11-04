"""Central state server: the latest position, velocity, battery and link quality
of every drone, with the time each value arrived at the ground station.

Telemetry callbacks (real radio or simulator) call update(). The mission loop
and the safety monitor read snapshot(), which is a consistent copy taken under
one lock, so every module in one cycle sees the same global state.
"""
import threading
from dataclasses import dataclass, replace

import numpy as np


@dataclass
class DroneState:
    name: str
    pos: np.ndarray = None          # m, world frame, from the drone's onboard EKF
    vel: np.ndarray = None          # m/s
    vbat: float = None              # V
    n_bs: int = None                # Lighthouse base stations in use (onboard)
    link_quality: float = None      # %, from the Crazyradio
    t_update: float = None          # GCS time of the last telemetry packet [s]
    t_prev: float = None            # GCS time of the packet before that
    pos_prev: np.ndarray = None
    packets: int = 0
    connected: bool = True

    def age(self, now):
        """Seconds since the last telemetry packet (inf if none yet)."""
        return float('inf') if self.t_update is None else now - self.t_update

    def jump(self):
        """Distance between the last two position samples (0 if fewer than two)."""
        if self.pos is None or self.pos_prev is None:
            return 0.0
        return float(np.linalg.norm(self.pos - self.pos_prev))


class StateServer:
    def __init__(self, names, clock):
        self.clock = clock          # function returning GCS time in seconds
        self._lock = threading.Lock()
        self._states = {n: DroneState(n) for n in names}

    @property
    def names(self):
        return list(self._states)

    def update(self, name, pos=None, vel=None, vbat=None, n_bs=None):
        now = self.clock()
        with self._lock:
            s = self._states[name]
            if pos is not None:
                s.pos_prev = s.pos
                s.pos = np.asarray(pos, dtype=float)
                s.t_prev, s.t_update = s.t_update, now
                s.packets += 1
            if vel is not None:
                s.vel = np.asarray(vel, dtype=float)
            if vbat is not None:
                s.vbat = float(vbat)
            if n_bs is not None:
                s.n_bs = int(n_bs)

    def update_link(self, name, link_quality=None, connected=None):
        with self._lock:
            s = self._states[name]
            if link_quality is not None:
                s.link_quality = float(link_quality)
            if connected is not None:
                s.connected = connected

    def remove(self, name):
        with self._lock:
            self._states.pop(name, None)

    def snapshot(self):
        """{name: DroneState} copy, safe to read without the lock."""
        with self._lock:
            return {n: replace(s) for n, s in self._states.items()}

    def positions(self, names):
        snap = self.snapshot()
        return np.array([snap[n].pos for n in names])
