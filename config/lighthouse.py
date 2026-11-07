"""Lighthouse base station poses in the world frame.

World frame: origin on the floor at the CENTRE of the 6 x 6 x 6 m cage, z up,
+x towards the east wall, +y towards the north wall.

The poses below are the PLANNED layout from the coverage planner
(config/lighthouse_plan.json, 5 Nov): one base station at the centre of each
wall, 3.2 m up, facing the arena centre, tilted 36 to 38 degrees down. The
simulator uses them for its Lighthouse model. Once the base stations are
mounted, either:

1. From cfclient (easiest with 4 base stations): Lighthouse tab, "Manage
   geometry", estimate the geometry, then "Save system config" to
   config/lighthouse_system.yaml. scripts/lh_set_geometry reads that file
   first, or
2. Measure the real poses and replace the planned values below, setting
   'source' to 'measured'.

Fields:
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
PLAN_FILE = 'config/lighthouse_plan.json'

# Planned layout (coverage planner, 5 Nov). Planner walls W/E/S/N = -x/+x/-y/+y,
# "along 3" of a 6 m wall = its centre, pan 0 = facing straight into the arena.
BASE_STATIONS = [
    {'channel': 1, 'wall': 'W', 'position': [-3.0, 0.0, 3.2], 'yaw_deg': 0.0, 'tilt_down_deg': 38.0,
     'roll_deg': 0.0, 'source': 'planned'},
    {'channel': 2, 'wall': 'E', 'position': [3.0, 0.0, 3.2], 'yaw_deg': 180.0, 'tilt_down_deg': 36.0,
     'roll_deg': 0.0, 'source': 'planned'},
    {'channel': 3, 'wall': 'S', 'position': [0.0, -3.0, 3.2], 'yaw_deg': 90.0, 'tilt_down_deg': 36.0,
     'roll_deg': 0.0, 'source': 'planned'},
    {'channel': 4, 'wall': 'N', 'position': [0.0, 3.0, 3.2], 'yaw_deg': -90.0, 'tilt_down_deg': 36.0,
     'roll_deg': 0.0, 'source': 'planned'},
]

# What is actually hanging on the walls right now, wall -> channel set on the
# back of that base station. 7 Nov 2026: two stations on ADJACENT walls (W and S
# in this frame) until the aluminium profiles for the other two arrive. When all
# four are up, set INSTALLED = {'W': 1, 'E': 2, 'S': 3, 'N': 4} (or the real channels).
# The simulator, the coverage map and lh_set_geometry all use only these.
INSTALLED = {'W': 1, 'S': 2}

# Visibility rules, the same numbers the coverage planner uses.
#   usable    = inside the full field of view, within RANGE_MAX, base station at
#               least ELEV_MIN above the deck's horizon (the deck's sensors face up)
#   confident = inside the field of view narrowed by CONF_MARGIN on each axis,
#               within RANGE_CONF and at least ELEV_CONF above the horizon
#   good fix  = 2 or more confident base stations whose beams to the drone cross
#               at CROSS_MIN degrees or more (otherwise depth is poorly determined)
COVERAGE = {
    'FOV_H': 150.0, 'FOV_V': 110.0, 'CONF_MARGIN': 10.0,
    'RANGE_MAX': 7.0, 'RANGE_CONF': 5.0,
    'ELEV_MIN': 5.0, 'ELEV_CONF': 15.0,
    'CROSS_MIN': 30.0,
}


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


def configured(plan=False):
    """Base stations that are installed (INSTALLED) and have a pose, with the channel
    that is set on the real base station. plan=True: the full 4-station plan."""
    out = []
    for bs in BASE_STATIONS:
        if plan:
            out.append(bs)
        elif bs['wall'] in INSTALLED:
            out.append(dict(bs, channel=INSTALLED[bs['wall']]))
    return [bs for bs in out
            if bs['position'] is not None
            and (bs.get('rotation_matrix') is not None
                 or (bs['yaw_deg'] is not None and bs['tilt_down_deg'] is not None))]


def planned_only():
    """True while the poses are still the plan, not measured on the real mounts."""
    return any(bs.get('source') == 'planned' for bs in configured())
