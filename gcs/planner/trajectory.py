"""Synchronized straight-line moves with a minimum-jerk time profile (FR5, R4).

Every drone moves on the straight line from its start to its slot:
    p_i(t) = a_i + (b_i - a_i) s(t / T),   s(u) = 10u^3 - 15u^4 + 6u^5
s(u) starts and ends with zero velocity and zero acceleration, so the motion is
smooth. ALL drones use the same duration T, so they all start and arrive at the
same time. T is the smallest time that keeps the longest move inside the
velocity and acceleration limits:
    peak speed = 1.875 d / T          ->  T >= 1.875 d / V_MAX
    peak accel = 5.7735 d / T^2       ->  T >= sqrt(5.7735 d / A_MAX)
"""
import math
import time

import numpy as np

from config import arena
from gcs.planner.assignment import assign

PEAK_VEL = 1.875                 # max of s'(u)
PEAK_ACC = 10 / math.sqrt(3)     # max of |s''(u)| = 5.7735


def s_profile(u):
    u = min(max(u, 0.0), 1.0)
    return 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5, 30 * u ** 2 - 60 * u ** 3 + 30 * u ** 4


def move_time(dist, v_max=None, a_max=None, t_min=None):
    v_max = arena.V_MAX if v_max is None else v_max
    a_max = arena.A_MAX if a_max is None else a_max
    t_min = arena.MIN_MOVE_TIME if t_min is None else t_min
    return max(t_min, PEAK_VEL * dist / v_max, math.sqrt(PEAK_ACC * dist / a_max))


class SyncMove:
    """Synchronized move of all drones from starts to goals in duration T."""

    def __init__(self, starts, goals, duration):
        self.a = np.asarray(starts, dtype=float)
        self.b = np.asarray(goals, dtype=float)
        self.T = float(duration)

    def at(self, t):
        """(positions, velocities) of the nominal path at time t since the start."""
        s, ds = s_profile(t / self.T)
        delta = self.b - self.a
        return self.a + delta * s, delta * ds / self.T

    def peak_speed(self):
        return float(np.max(np.linalg.norm(self.b - self.a, axis=1))) * PEAK_VEL / self.T


def plan_move(starts, goals, use_assignment=True):
    """Assignment + synchronized move. Returns (move, order, info). goals are the
    slots; drone i is sent to goals[order[i]]."""
    t0 = time.perf_counter()
    starts = np.asarray(starts, dtype=float)
    goals = np.asarray(goals, dtype=float)
    if use_assignment:
        order, cost, t_assign = assign(starts, goals)
    else:
        order = np.arange(len(starts))
        cost = float(np.sum((starts - goals) ** 2))
        t_assign = 0.0
    targets = goals[order]
    dist = float(np.max(np.linalg.norm(targets - starts, axis=1)))
    move = SyncMove(starts, targets, move_time(dist))
    info = {'plan_ms': (time.perf_counter() - t0) * 1000, 'assign_ms': t_assign * 1000,
            'cost': cost, 'duration': move.T, 'max_dist': dist, 'order': order.tolist()}
    return move, order, info
