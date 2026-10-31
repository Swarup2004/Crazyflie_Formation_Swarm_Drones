"""CBF (control barrier function) safety filter, solved as a QP at the ground
station every control cycle (R5).

Model: the ground station integrates one reference point r_i per drone,
r_i <- r_i + u_i dt, and streams r_i as the position setpoint. So the references
follow a single integrator with input u_i (a velocity). The drones' onboard
controllers track r_i; CBF_MARGIN covers the tracking error.

Barrier for every pair (i, j), with W = diag(1/a^2, 1/a^2, 1/c^2),
a = R_XY + margin, c = R_Z + margin:
    h_ij = (r_i - r_j)^T W (r_i - r_j) - 1          (h >= 0 means outside the ellipsoid)
    dh/dt = 2 (r_i - r_j)^T W (u_i - u_j)
CBF condition:  dh/dt >= -gamma h.  It is linear in u. Geofence, per axis:
    u_ik >= -gamma (r_ik - lo_k)      and      -u_ik >= -gamma (hi_k - r_ik)

QP:  min sum_i ||u_i - u_nom_i||^2  subject to all the conditions above and |u| <= V_MAX.

Why this is provably safe: if every h >= 0 at the start, the CBF condition keeps
h >= 0 for all time (forward invariance). And u = 0 always satisfies every
condition when the references are inside the safe set (left side 0, right side
<= 0), so the QP never becomes infeasible. If the solver ever fails anyway, the
filter returns u = 0 (hold), which is safe for the same reason.
"""
import time

import numpy as np
from scipy.optimize import minimize

from config import arena


class CBFFilter:
    def __init__(self, r_xy=None, r_z=None, margin=None, gamma=None, v_max=None,
                 fence_lo=None, fence_hi=None, nudge=None):
        m = arena.CBF_MARGIN if margin is None else margin
        a = (arena.R_XY if r_xy is None else r_xy) + m
        c = (arena.R_Z if r_z is None else r_z) + m
        self.W = np.diag([1 / a ** 2, 1 / a ** 2, 1 / c ** 2])
        self.gamma = arena.CBF_GAMMA if gamma is None else gamma
        self.v_max = arena.V_MAX if v_max is None else v_max
        self.lo = np.array(arena.fence_min() if fence_lo is None else fence_lo, dtype=float)
        self.hi = np.array(arena.fence_max() if fence_hi is None else fence_hi, dtype=float)
        self.nudge = arena.DEADLOCK_NUDGE if nudge is None else nudge

    # ---- barrier values ---------------------------------------------------------
    def h_pairs(self, r):
        n = len(r)
        out = {}
        for i in range(n):
            for j in range(i + 1, n):
                d = r[i] - r[j]
                out[(i, j)] = float(d @ self.W @ d - 1.0)
        return out

    def constraints(self, r):
        """A u >= b as (A, b) for the flattened u (3N)."""
        n = len(r)
        rows, b = [], []
        for (i, j), h in self.h_pairs(r).items():
            g = 2 * self.W @ (r[i] - r[j])
            row = np.zeros(3 * n)
            row[3 * i:3 * i + 3] = g
            row[3 * j:3 * j + 3] = -g
            rows.append(row)
            b.append(-self.gamma * h)
        for i in range(n):
            for k in range(3):
                row = np.zeros(3 * n)
                row[3 * i + k] = 1.0
                rows.append(row)
                b.append(-self.gamma * (r[i, k] - self.lo[k]))
                rows.append(-row)
                b.append(-self.gamma * (self.hi[k] - r[i, k]))
        return np.array(rows), np.array(b)

    # ---- deadlock nudge (changes only the nominal input, not the guarantee) ------
    def nudged(self, r, u_nom):
        """Two drones approaching each other head on would both stop at the barrier.
        Add a small sideways velocity (both swirl the same way round, like a
        roundabout) to every pair that is close and closing."""
        u = u_nom.copy()
        if self.nudge <= 0:
            return u
        for (i, j), h in self.h_pairs(r).items():
            d = r[i] - r[j]
            closing = d @ (u_nom[i] - u_nom[j]) < 0
            if h < 4.0 and closing:
                side = np.cross([0.0, 0.0, 1.0], d)
                if np.linalg.norm(side) < 1e-6:          # stacked vertically: pick x
                    side = np.array([1.0, 0.0, 0.0])
                side = side / np.linalg.norm(side)
                u[i] += self.nudge * side
                u[j] -= self.nudge * side
        return u

    # ---- the filter ---------------------------------------------------------------
    def filter(self, refs, u_nom):
        """refs, u_nom: (N, 3). Returns (u, info)."""
        t0 = time.perf_counter()
        r = np.asarray(refs, dtype=float)
        n = len(r)
        u0 = np.clip(self.nudged(r, np.asarray(u_nom, dtype=float)), -self.v_max, self.v_max).ravel()
        A, b = self.constraints(r)
        slack = A @ u0 - b
        info = {'active': False, 'fallback': False, 'min_h': min(self.h_pairs(r).values(), default=np.inf)}
        if np.all(slack >= -1e-9):
            info['solve_ms'] = (time.perf_counter() - t0) * 1000
            return u0.reshape(n, 3), info

        res = minimize(lambda u: float(np.sum((u - u0) ** 2)), np.zeros(3 * n),
                       jac=lambda u: 2 * (u - u0), method='SLSQP',
                       bounds=[(-self.v_max, self.v_max)] * (3 * n),
                       constraints=[{'type': 'ineq', 'fun': lambda u: A @ u - b, 'jac': lambda u: A}],
                       options={'maxiter': 100, 'ftol': 1e-10})
        u = res.x
        if not res.success or np.any(A @ u - b < -1e-6):
            u = np.zeros(3 * n)                          # hold: always safe, see module docstring
            info['fallback'] = True
        info['active'] = True
        info['solve_ms'] = (time.perf_counter() - t0) * 1000
        return u.reshape(n, 3), info
