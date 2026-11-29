"""Every number the ground station uses, in one place.

World frame = the Lighthouse frame. These values assume the origin is on the
floor in the CENTRE of the 6 x 6 x 6 m arena, with z up. If the base station
setup puts the origin somewhere else (for example in a corner), change
ARENA_MIN / ARENA_MAX and SHOW_CENTER here and nothing else.
"""
import math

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
# 29 Nov 2026: 3 stations (N, W, E) up, so the box grows to fit the 4-drone show (line spans x +/-1.5 m,
# tetrahedron top 1.8 m). The S station is loose and left out until it is fixed.
FLIGHT_BOX = ((-1.8, -1.5, 0.0), (1.8, 1.5, 2.0))   # m, (min, max)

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
VBAT_TAKEOFF_MIN = 3.4          # V at rest, checked before takeoff. Must stay above VBAT_FLIGHT_MIN
VBAT_FLIGHT_MIN = 3.2           # V under load, land all below this
# 29 Nov 2026, on the user's request for filming: False switches BOTH battery checks off
# (the 3.4 V takeoff check and the 3.2 V in-flight land-all). A drone with a flat battery then
# flies until it can no longer hold itself up. Set back to True for normal flying.
BATTERY_CHECKS = True

# ---- Heading -------------------------------------------------------------------
# World frame since 9 Nov 2026 (graph paper): x to the drone's right, y forward, z up.
# Back to nose along +y (yaw 90) on 20 Nov 2026, the 9 Nov setup. Nose along +x (yaw 0) was tried that day. With the
# nose along +y the front station (LH1) was straight ahead and heard only 25 to 70% of the
# time; along +x it sits at the drone's side and cf2 heard both stations 92% of the time.
# Set 90.0 to go back to nose along +y. Careful with units: takeoff, go_to,
# land and kalman.initialYaw take radians, send_position_setpoint takes degrees.
NOSE_YAW_DEG = 90.0
NOSE_YAW_RAD = math.radians(NOSE_YAW_DEG)

# ---- LEDs ----------------------------------------------------------------------
# Crazyflie led.bitmask: bit 7 = the ground station controls the LEDs, bits 2 and 4 = the
# two front red LEDs (checked by eye on cf1, 9 Nov 2026). 0 = the firmware controls them.
# Dark in flight, solid red on the drone that caused a safety stop. Saves almost no
# battery (about 1 %); the point is that a fault is easy to see.
LED_QUIET_IN_FLIGHT = True
LED_NORMAL = 0
LED_QUIET = 128
LED_FAULT = 148
# 29 Nov 2026: for filming, the two front red LEDs blink on every drone while it flies, so the
# drones show up on camera. 'quiet' keeps them dark. The drone at fault after a safety stop
# still gets a steady red (LED_FAULT), which is easy to tell from the blink.
LED_IN_FLIGHT = 'blink'          # 'blink' or 'quiet'
LED_SHOW = 148                   # front reds on, same bits as LED_FAULT
LED_BLINK_HALF_PERIOD = 0.5      # s on, then s off

# ---- Estimator -----------------------------------------------------------------
# Position must hold within this for 2 s before takeoff. Default was 1.5. Loosened on
# 8 Nov 2026, when the Lighthouse estimate wandered 2 to 5 cm on the floor.
SETTLE_STILL_CM = 4.0

# ---- Takeoff, landing, formations ----------------------------------------------
TAKEOFF_HEIGHT = 0.5            # m above the start spot (CLAUDE.md rule)
TAKEOFF_TIME = 2.5              # s
LAND_SPEED = 0.3                # m/s
MIN_START_SPACING = 0.5         # m between drones on the ground before takeoff
MIN_BASE_STATIONS = 2           # base stations a drone must use before takeoff
# 29 Nov 2026: moved 0.3 m towards +y and 0.2 m lower. With N, W and E up (S left out) the
# coverage model gives every slot of every 4-drone shape a good fix either way, but the
# crossing angle between station beams improves towards +y (worst slot 66 -> 74 degrees).
# Lower = less height to fall and less battery for the climb; tetrahedron top 1.61 m.
SHOW_CENTER = (0.0, 0.3, 1.0)   # m, formation centre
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
