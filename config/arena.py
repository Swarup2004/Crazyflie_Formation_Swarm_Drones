"""Every number the ground station uses, in one place.

World frame = the Lighthouse frame. These values assume the origin is on the
floor in the CENTRE of the 6 x 6 x 6 m arena, with z up. If the base station
setup puts the origin somewhere else (for example in a corner), change
ARENA_MIN / ARENA_MAX and SHOW_CENTER here and nothing else.
"""

# ---- Arena and geofence -------------------------------------------------------
ARENA_MIN = (-3.0, -3.0, 0.0)   # m
ARENA_MAX = (3.0, 3.0, 6.0)     # m
FENCE_MARGIN = 0.4              # m, geofence = arena shrunk by this on every side
# Flying high gives nothing for this project and a fall hurts more, so cap the height.
FENCE_Z_MAX = 2.5               # m

# While only 2 base stations are up (7 Nov 2026, adjacent walls), every flight stays
# inside this box around the arena centre, where both stations give a good fix
# (scripts/lh_coverage: 99.8 % good from 0.3 to 1.5 m). The geofence is the box itself.
# Set to None once all 4 base stations are mounted.
FLIGHT_BOX = ((-1.0, -1.0, 0.0), (1.0, 1.0, 1.5))   # m, (min, max)

# ---- Inter-agent keep-out ellipsoid (centre to centre) ------------------------
# ||E^-1 (p_i - p_j)|| >= 1 with E = diag(R_XY, R_XY, R_Z). Tuned by the downwash test.
R_XY = 0.15                     # m
R_Z = 0.30                      # m
# The CBF keeps the REFERENCES this much further apart, to cover tracking error.
CBF_MARGIN = 0.10               # m, added to R_XY and R_Z inside the CBF only
CBF_GAMMA = 2.0                 # 1/s, how fast the CBF lets a pair approach its boundary
# Right-hand-rule nudge so two drones flying head on do not stop in front of each other.
DEADLOCK_NUDGE = 0.15           # m/s

# ---- Motion limits --------------------------------------------------------------
V_MAX = 0.5                     # m/s, per axis, for planned moves and the CBF output
A_MAX = 0.6                     # m/s^2, used to time the min-jerk moves
MIN_MOVE_TIME = 2.0             # s, no transition is planned faster than this
TRACK_GAIN = 2.0                # 1/s, pulls the reference back onto the nominal path
# The setpoint sent is r + SETPOINT_LEAD * u: "where the drone should be a moment from
# now". It cancels most of the onboard position controller's lag on moving references.
# Tune on hardware in week 3 (tracking test). |lead * u| <= 0.15 * 0.5 = 7.5 cm < CBF_MARGIN.
SETPOINT_LEAD = 0.15            # s

# ---- Control and telemetry ----------------------------------------------------
CONTROL_PERIOD = 0.05           # s, 20 Hz setpoint stream to every drone
TELEMETRY_PERIOD_MS = 50        # FR3: state at the GCS at most 50 ms old
LINK_TIMEOUT = 0.30             # s, FR6 / R6
MAX_JUMP = 0.25                 # m between two telemetry samples = broken estimate
TRACK_ERR_MAX = 0.30            # m from the setpoint for 0.3 s = drone not following commands
LH_LOST_TIME = 0.5              # s with no Lighthouse base station in use = estimate drifting, land all

# ---- Battery --------------------------------------------------------------------
VBAT_TAKEOFF_MIN = 3.7          # V at rest, checked before takeoff
VBAT_FLIGHT_MIN = 3.2           # V under load, land all below this

# ---- Takeoff, landing, formations ----------------------------------------------
TAKEOFF_HEIGHT = 0.5            # m above the start spot (CLAUDE.md rule)
TAKEOFF_TIME = 2.5              # s
LAND_SPEED = 0.3                # m/s
MIN_START_SPACING = 0.5         # m between drones on the ground before takeoff
MIN_BASE_STATIONS = 2           # base stations a drone must use before takeoff
SHOW_CENTER = (0.0, 0.0, 1.2)   # m, formation centre
SHOW_SCALE = 1.0                # m, side length of the shapes
FORMATION_TOL = 0.10            # m, eps_f: a drone has "arrived" inside this
HOLD_TIME = 10.0                # s, formation hold used for the accuracy metric
ROTATE_RATE = 0.25              # rad/s, rotating square


def fence_min():
    lo = tuple(a + FENCE_MARGIN for a in ARENA_MIN)
    if FLIGHT_BOX is not None:
        lo = tuple(max(a, b) for a, b in zip(lo, FLIGHT_BOX[0]))
    return lo


def fence_max():
    x, y, z = (a - FENCE_MARGIN for a in ARENA_MAX)
    hi = (x, y, min(z, FENCE_Z_MAX))
    if FLIGHT_BOX is not None:
        hi = tuple(min(a, b) for a, b in zip(hi, FLIGHT_BOX[1]))
    return hi
