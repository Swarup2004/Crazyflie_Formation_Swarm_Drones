"""Shape library (FR4, R3): line, square, diamond, tetrahedron (3D) and a rotating
square (dynamic formation).

A shape is a set of slots s_k defined around the origin. The commanded formation
is c + k R s_k (centre c, scale k, yaw rotation R), as in the problem statement.
Shapes for N != 4 drones: line works for any N. With 3 drones (while only 3 are
flyable): triangle, vertical triangle (3D) and a rotating triangle. The others need 4.
"""
import math

import numpy as np

from config import arena


def _line(n):
    xs = np.linspace(-(n - 1) / 2, (n - 1) / 2, n)
    return np.column_stack([xs, np.zeros(n), np.zeros(n)])


def _square(n):
    _need(n, 4, 'square')
    h = 0.5
    return np.array([[h, h, 0], [-h, h, 0], [-h, -h, 0], [h, -h, 0]], dtype=float)


def _diamond(n):
    # Rhombus: long diagonal 1.6, short diagonal 1.0 (in units of the scale).
    _need(n, 4, 'diamond')
    return np.array([[0.8, 0, 0], [0, 0.5, 0], [-0.8, 0, 0], [0, -0.5, 0]], dtype=float)


def _tetrahedron(n):
    # Regular tetrahedron with edge 1, centroid at the origin. Three drones in a
    # horizontal triangle, one above the triangle's centre. Nobody is directly
    # above anybody else, so there is no downwash on the lower layer.
    _need(n, 4, 'tetrahedron')
    r = 1 / math.sqrt(3)                      # circumradius of the base triangle
    h = math.sqrt(2 / 3)                      # height of the tetrahedron
    base = [[r * math.cos(a), r * math.sin(a), -h / 4] for a in (0, 2 * math.pi / 3, 4 * math.pi / 3)]
    return np.array(base + [[0, 0, 3 * h / 4]], dtype=float)


def _triangle(n):
    # Equilateral, side 1, centroid at the origin, flat.
    _need(n, 3, 'triangle')
    r = 1 / math.sqrt(3)
    return np.array([[r * math.cos(a), r * math.sin(a), 0] for a in (0, 2 * math.pi / 3, 4 * math.pi / 3)])


def _vertical_triangle(n):
    # Equilateral, side 1, standing in the x-z plane (the 3D shape for 3 drones). The top
    # drone is above the middle of the base, not above a drone: no downwash on the others.
    _need(n, 3, 'vertical_triangle')
    h = math.sqrt(3) / 2
    return np.array([[-0.5, 0, -h / 3], [0.5, 0, -h / 3], [0, 0, 2 * h / 3]])


def _need(n, k, name):
    if n != k:
        raise ValueError(f'{name} needs exactly {k} drones, got {n}')


SLOTS = {'line': _line, 'square': _square, 'diamond': _diamond, 'tetrahedron': _tetrahedron,
         'rotating_square': _square, 'triangle': _triangle, 'vertical_triangle': _vertical_triangle,
         'rotating_triangle': _triangle}
SHAPES = ['line', 'square', 'diamond', 'tetrahedron', 'rotating_square']   # the 4 drone library (FR4)
THREE_DRONE_SHAPES = ['line', 'triangle', 'vertical_triangle', 'rotating_triangle']


def _rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


class Shape:
    """Slots of one formation. positions(t) / velocities(t) give the target of every
    slot at time t since the formation was reached (static shapes ignore t)."""

    def __init__(self, name, n, center=None, scale=None, yaw=0.0, rate=0.0):
        self.name = name
        self.n = n
        self.center = np.array(center if center is not None else arena.SHOW_CENTER, dtype=float)
        self.scale = arena.SHOW_SCALE if scale is None else scale
        self.yaw = yaw
        self.rate = rate                       # rad/s about the centre's vertical axis
        self.local = SLOTS[name](n) * self.scale

    @property
    def dynamic(self):
        return self.rate != 0.0

    def positions(self, t=0.0):
        return self.center + self.local @ _rot_z(self.yaw + self.rate * t).T

    def velocities(self, t=0.0):
        if not self.dynamic:
            return np.zeros((self.n, 3))
        rel = self.positions(t) - self.center
        return self.rate * np.column_stack([-rel[:, 1], rel[:, 0], np.zeros(self.n)])

    def min_pair_metric(self, r_xy=None, r_z=None):
        """Smallest ellipsoidal distance between any two slots (must be > 1)."""
        r_xy = arena.R_XY if r_xy is None else r_xy
        r_z = arena.R_Z if r_z is None else r_z
        p = self.positions()
        best = float('inf')
        for i in range(self.n):
            for j in range(i + 1, self.n):
                d = (p[i] - p[j]) / np.array([r_xy, r_xy, r_z])
                best = min(best, float(np.linalg.norm(d)))
        return best


def make_shape(name, n, **kw):
    if name.startswith('rotating') and 'rate' not in kw:
        kw['rate'] = arena.ROTATE_RATE
    return Shape(name, n, **kw)
