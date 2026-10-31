"""Agent-to-slot assignment (FR5, R3): the linear assignment problem that minimizes
the total SQUARED travel distance, solved with the Hungarian algorithm
(scipy.optimize.linear_sum_assignment).

Why squared distance: with this assignment and synchronized straight-line moves
(all drones start and arrive together), the paths of two drones cannot cross as
long as start and goal points are far enough apart (Turpin, Michael and Kumar,
CAPT, 2014). So the assignment alone already removes most conflicts, and the CBF
only has to handle what is left.
"""
import time

import numpy as np
from scipy.optimize import linear_sum_assignment


def cost_matrix(starts, goals):
    d = starts[:, None, :] - goals[None, :, :]
    return np.einsum('ijk,ijk->ij', d, d)


def assign(starts, goals):
    """starts, goals: (N, 3). Returns (order, cost, seconds) where drone i goes to
    goals[order[i]]."""
    t0 = time.perf_counter()
    starts = np.asarray(starts, dtype=float)
    goals = np.asarray(goals, dtype=float)
    if starts.shape != goals.shape:
        raise ValueError(f'{len(starts)} drones but {len(goals)} slots')
    c = cost_matrix(starts, goals)
    rows, cols = linear_sum_assignment(c)
    order = np.empty(len(starts), dtype=int)
    order[rows] = cols
    return order, float(c[rows, cols].sum()), time.perf_counter() - t0
