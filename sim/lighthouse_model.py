"""Lighthouse model for the simulator: which base stations a drone can see from
where it is, and how good its position estimate is because of that.

Visibility uses the same rules as the coverage planner (config/lighthouse.py,
COVERAGE): field of view, range, and the base station's elevation above the
deck's horizon (the deck's sensors face up). Not modelled: other drones or the
cage blocking a beam, and reflections.

Estimate quality, from what the real Crazyflie EKF does:
  good      2+ confident base stations, beams crossing at 30 deg or more:
            small noise, any drift pulled back quickly
  weak      2+ usable base stations but not a good fix: larger noise
  single    1 usable base station: depth (along the beam) is poorly known
  none      0 base stations: the EKF runs on the IMU alone and drifts
"""
import math

import numpy as np

from config import lighthouse

GOOD, WEAK, SINGLE, NONE = 'good', 'weak', 'single', 'none'

# Estimate error per quality level, scaled by the simulator's base noise (5 mm):
#   noise   standard deviation of the fast estimate noise, in units of the base noise
#   pull    1/s, how fast an accumulated bias is pulled back to zero
#   drift   m/s^2 per sqrt(s), random walk of the bias velocity (IMU-only drift)
LEVELS = {
    GOOD:   {'noise': 1.0, 'pull': 3.0, 'drift': 0.0},
    WEAK:   {'noise': 3.0, 'pull': 1.0, 'drift': 0.0},
    SINGLE: {'noise': 6.0, 'pull': 0.3, 'drift': 0.05},
    NONE:   {'noise': 0.0, 'pull': 0.0, 'drift': 0.4},
}


class LighthouseModel:
    def __init__(self, stations=None, coverage=None):
        stations = stations if stations is not None else lighthouse.configured()
        c = dict(lighthouse.COVERAGE, **(coverage or {}))
        self.c = c
        self.t = np.array([bs['position'] for bs in stations], dtype=float).reshape(-1, 3)              # (K, 3)
        self.R = np.array([lighthouse.rotation_matrix(bs) for bs in stations], dtype=float).reshape(-1, 3, 3)
        # R: (K, 3, 3), base station frame -> world
        self.channels = [bs['channel'] for bs in stations]

    def visibility(self, p):
        """(usable[K], confident[K], unit vectors drone -> base station [K, 3])."""
        p = np.asarray(p, dtype=float)
        d = p - self.t                                         # base station -> drone, world
        dist = np.linalg.norm(d, axis=1)
        v = np.einsum('kji,kj->ki', self.R, d)                 # in each base station's frame
        az = np.degrees(np.arctan2(v[:, 1], v[:, 0]))
        el = np.degrees(np.arctan2(v[:, 2], v[:, 0]))
        elev = np.degrees(np.arcsin(np.clip(-d[:, 2] / np.maximum(dist, 1e-9), -1, 1)))
        c = self.c
        front = v[:, 0] > 0
        usable = (front & (np.abs(az) <= c['FOV_H'] / 2) & (np.abs(el) <= c['FOV_V'] / 2)
                  & (dist <= c['RANGE_MAX']) & (elev >= c['ELEV_MIN']))
        confident = (front & (np.abs(az) <= c['FOV_H'] / 2 - c['CONF_MARGIN'])
                     & (np.abs(el) <= c['FOV_V'] / 2 - c['CONF_MARGIN'])
                     & (dist <= c['RANGE_CONF']) & (elev >= c['ELEV_CONF']))
        rays = -d / np.maximum(dist, 1e-9)[:, None]
        return usable, confident, rays

    def quality(self, p):
        """(level, number of usable base stations, best crossing angle in degrees)."""
        usable, confident, rays = self.visibility(p)
        n_use = int(usable.sum())
        conf = np.flatnonzero(confident)
        best = 0.0
        for a in range(len(conf)):
            for b in range(a + 1, len(conf)):
                ang = math.degrees(math.acos(float(np.clip(rays[conf[a]] @ rays[conf[b]], -1, 1))))
                best = max(best, min(ang, 180 - ang))
        if len(conf) >= 2 and best >= self.c['CROSS_MIN']:
            level = GOOD
        elif n_use >= 2:
            level = WEAK
        elif n_use == 1:
            level = SINGLE
        else:
            level = NONE
        return level, n_use, best


class EstimateError:
    """Error of one drone's onboard estimate (estimate = true position + error).
    The drone steers by its estimate, so this error also moves the real drone."""

    def __init__(self, rng, base_noise):
        self.rng = rng
        self.base = base_noise
        self.bias = np.zeros(3)
        self.bias_vel = np.zeros(3)
        self.fast = np.zeros(3)
        self.level = GOOD
        self.n_bs = 0

    def update(self, level, n_bs, dt, tau=0.1):
        self.level, self.n_bs = level, n_bs
        lv = LEVELS[level]
        if lv['drift'] > 0:
            self.bias_vel += self.rng.normal(0, lv['drift'] * math.sqrt(dt), 3)
        else:
            self.bias_vel *= max(0.0, 1 - 5.0 * dt)
        self.bias += (self.bias_vel - lv['pull'] * self.bias) * dt
        sigma = lv['noise'] * self.base
        # fast noise: first-order filtered (the EKF smooths its measurements)
        self.fast += -self.fast / tau * dt + sigma * math.sqrt(2 * dt / tau) * self.rng.normal(0, 1, 3)

    @property
    def error(self):
        return self.bias + self.fast
