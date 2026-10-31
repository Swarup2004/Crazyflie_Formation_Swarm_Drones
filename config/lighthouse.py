"""Lighthouse base station poses in the world frame.

Two ways to give the geometry to the drones (scripts/lh_set_geometry.py):

1. From cfclient (easiest with 4 base stations): Lighthouse tab, "Manage
   geometry", estimate the geometry, then "Save system config" to
   config/lighthouse_system.yaml. The script reads that file.

2. From measured poses: fill in BASE_STATIONS below.
   - channel: the channel set on the base station (1 to 16).
   - position: [x, y, z] of the lens centre in metres, world frame.
   - yaw_deg: the direction the base station faces, seen from above,
     measured from +x towards +y (0 = facing +x, 90 = facing +y).
   - tilt_down_deg: how far it is tilted down from horizontal.
   - roll_deg: rotation about its own facing direction, normally 0.
   Or give rotation_matrix (3 x 3, base station frame -> world) directly.

After writing, check with  python -m scripts.lh_check  and measure the error at
known floor points with  python -m scripts.lh_calibrate verify.
"""
import math

SYSTEM_FILE = 'config/lighthouse_system.yaml'

# Fill these in when the poses are known (None = not set yet).
BASE_STATIONS = [
    {'channel': 1, 'position': None, 'yaw_deg': None, 'tilt_down_deg': None, 'roll_deg': 0.0},
    {'channel': 2, 'position': None, 'yaw_deg': None, 'tilt_down_deg': None, 'roll_deg': 0.0},
    {'channel': 3, 'position': None, 'yaw_deg': None, 'tilt_down_deg': None, 'roll_deg': 0.0},
    {'channel': 4, 'position': None, 'yaw_deg': None, 'tilt_down_deg': None, 'roll_deg': 0.0},
]


def rotation_matrix(bs):
    """Base station frame (x out of the lens, y left, z up) -> world frame."""
    if bs.get('rotation_matrix') is not None:
        return [list(map(float, row)) for row in bs['rotation_matrix']]
    yaw = math.radians(bs['yaw_deg'])
    pitch = math.radians(bs['tilt_down_deg'])   # positive about y turns +x downwards
    roll = math.radians(bs.get('roll_deg') or 0.0)
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    rz = [[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]
    ry = [[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]
    rx = [[1, 0, 0], [0, cr, -sr], [0, sr, cr]]

    def mul(a, b):
        return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    return mul(mul(rz, ry), rx)


def configured():
    """Base stations whose pose has been filled in."""
    return [bs for bs in BASE_STATIONS
            if bs['position'] is not None
            and (bs.get('rotation_matrix') is not None
                 or (bs['yaw_deg'] is not None and bs['tilt_down_deg'] is not None))]
