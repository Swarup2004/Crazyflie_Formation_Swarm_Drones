"""Virtual Crazyflies for test ladder step 1.

What is modelled (simple on purpose, but each item exists for a reason):
  * Position tracking: a damped second-order response to the setpoint
    (natural frequency 6 rad/s), roughly how fast a Crazyflie's PID follows a
    streamed position setpoint. It gives a realistic tracking lag of a few cm.
  * Lighthouse: each drone's onboard estimate depends on which of the 4 planned
    base stations (config/lighthouse.py) it can see from where it is
    (sim/lighthouse_model.py): small noise with a good fix, more noise with a
    weak one, poor depth with one base station, IMU drift with none. The drone
    steers by its ESTIMATE, so a bad estimate also moves the real drone; the
    true position is kept separately for the safety statistics.
  * Telemetry: one packet per drone every 50 ms, random packet loss, and the
    time stamp is the GCS clock, as on the real radio.
  * Takeoff / land: like the onboard high-level commander (smooth vertical move).
  * Setpoint watchdog: like the firmware, a drone that gets no setpoint for
    0.5 s levels out and holds, and after 2 s cuts its motors and falls.
  * Downwash: a drone under another one (horizontal distance < 0.2 m, up to
    0.6 m below) is pushed down. Used by the downwash test in simulation.
  * Battery: slow drain in flight plus sag under load.
  * Failure injection: link loss, low battery, a flyaway that leaves the
    geofence (ignores setpoints until it is told to land), estimate jump,
    Lighthouse loss (every beam to one drone blocked).

Time is virtual: wait(dt) advances the physics. With realtime=True it also
sleeps, so a run looks like the real thing.
"""
import time

import numpy as np

from config import arena
from gcs.planner.trajectory import s_profile
from gcs.swarm_manager import SwarmBackend, start_layout
from sim.lighthouse_model import GOOD, NONE, EstimateError, LighthouseModel

PHYS_DT = 0.01
WN, ZETA = 6.0, 0.9
WATCHDOG_LEVEL = 0.5
WATCHDOG_CUT = 2.0
DOWNWASH_R = 0.2
DOWNWASH_DEPTH = 0.6
DOWNWASH_ACC = 4.0      # m/s^2 at the centre of the downwash column
LH_EVERY = 5            # physics steps between Lighthouse visibility updates (50 ms)


class SimDrone:
    def __init__(self, name, start, vbat, rng):
        self.name = name
        self.p = np.array(start, dtype=float)
        self.v = np.zeros(3)
        self.ref = self.p.copy()
        self.vbat0 = vbat
        self.flight_time = 0.0
        self.mode = 'ground'          # ground, hl (takeoff/land), track, level, flyaway, falling, crashed
        self.hl = None                # (t0, z_from, z_to, duration)
        self.last_cmd = None
        self.armed = False
        self.link_up = True
        self.rng = rng
        self.bias = np.zeros(3)       # extra estimate error (jump injection)
        self.est_err = None           # EstimateError, set by SimSwarm
        self.lh_blind = False         # Lighthouse loss injection
        self.drift = np.zeros(3)      # constant push (geofence injection)
        self.battery_fault = False

    @property
    def flying(self):
        return self.mode in ('hl', 'track', 'level', 'flyaway')

    @property
    def est(self):
        """The drone's own position estimate (what it reports and steers by)."""
        return self.p + self.est_err.error + self.bias

    def vbat(self):
        if self.battery_fault:
            return 3.0
        v = self.vbat0 - 0.12 * self.flight_time / 60
        return v - (0.25 if self.flying else 0.0) + self.rng.normal(0, 0.01)


class SimSwarm(SwarmBackend):
    is_real = False

    def __init__(self, names=None, starts=None, realtime=False, noise=0.005, packet_loss=0.01, seed=1,
                 lighthouse=True):
        self.rng = np.random.default_rng(seed)
        self.realtime = realtime
        self.paused = False           # real-time mode only: freeze the clock (3D viewer pause)
        self.speed = 1.0              # real-time mode only: simulated seconds per wall second
        self.noise = noise
        self.packet_loss = packet_loss
        self.t = 0.0
        self._next_tel = 0.0
        names = list(names or ['cf1', 'cf2', 'cf3', 'cf4'])
        starts = starts or start_layout(len(names))
        self.all = {n: SimDrone(n, s, self.rng.uniform(4.05, 4.15), self.rng) for n, s in zip(names, starts)}
        self.lh = LighthouseModel() if lighthouse else None   # None: every drone always has a good fix
        for d in self.all.values():
            d.est_err = EstimateError(self.rng, noise)
        self._steps = 0
        self.lh_time = {}             # name -> seconds spent at each fix level while flying
        self.names = []
        self.starts = {}
        self.state = None
        self.injections = []          # (time, kind, drone)
        self.min_true_metric = float('inf')
        self.led_history = []         # every set_leds call, for the tests

    # ---- clock ---------------------------------------------------------------------
    def now(self):
        return self.t

    def wait(self, seconds):
        end = self.t + max(0.0, seconds)
        wall0, sim0, speed = time.monotonic(), self.t, self.speed
        while self.t < end - 1e-9:
            if self.realtime and (self.paused or self.speed != speed):
                while self.paused:              # the whole simulation (and the mission) stops
                    time.sleep(0.02)
                wall0, sim0, speed = time.monotonic(), self.t, self.speed
            self._step(min(PHYS_DT, end - self.t))
            if self.realtime:
                lag = (self.t - sim0) / speed - (time.monotonic() - wall0)
                if lag > 0:
                    time.sleep(lag)

    # ---- backend interface -----------------------------------------------------------
    def connect(self, names):
        missing = [n for n in names if n not in self.all]
        self.names = [n for n in names if n in self.all]
        return {n: 'no such simulated drone' for n in missing}

    def preflight(self):
        out = {}
        for n in self.names:
            d = self.all[n]
            if d.vbat() < arena.VBAT_TAKEOFF_MIN:
                out[n] = f'battery low ({d.vbat():.2f} V)'
                continue
            self.starts[n] = tuple(d.p)
            out[n] = None
        return out

    def start_telemetry(self, state):
        self.state = state

    def arm(self, names):
        for n in names:
            self.all[n].armed = True

    def takeoff(self, names, height, duration):
        for n in names:
            d = self.all[n]
            if d.link_up and d.armed:
                d.mode = 'hl'
                d.hl = (self.t, d.p[2], self.starts[n][2] + height, duration)
                d.ref = d.p.copy()
                d.ref[2] = self.starts[n][2] + height

    def send_setpoints(self, refs):
        for n, r in refs.items():
            d = self.all[n]
            if d.link_up and d.mode in ('hl', 'track', 'level'):   # a flyaway ignores setpoints
                d.ref = np.array(r, dtype=float)
                d.mode = 'track'
                d.last_cmd = self.t

    def land(self, names, duration):
        for n in names:
            d = self.all[n]
            if d.link_up and d.flying:
                d.mode = 'hl'
                d.ref = d.p.copy()
                d.hl = (self.t, d.p[2], self.starts[n][2], duration)

    def emergency_stop(self, names):
        for n in names:
            d = self.all[n]
            if d.link_up and d.flying:
                d.mode = 'falling'

    def set_leds(self, modes):
        self.led_history.append(dict(modes))

    # ---- failure injection ------------------------------------------------------------
    def inject(self, kind, drone, at):
        """kind: link, battery, flyaway, jump. Happens at sim time `at` (s since start)."""
        if kind not in ('link', 'battery', 'flyaway', 'jump', 'lighthouse'):
            raise ValueError(f'unknown failure {kind}')
        self.injections.append([at, kind, drone, False])

    def _apply_injections(self):
        for inj in self.injections:
            at, kind, n, done = inj
            if done or self.t < at:
                continue
            inj[3] = True
            d = self.all[n]
            if kind == 'link':
                d.link_up = False
                if self.state:
                    self.state.update_link(n, link_quality=0.0)
            elif kind == 'battery':
                d.battery_fault = True
            elif kind == 'flyaway':
                d.mode = 'flyaway'                       # ignores setpoints, drifts +x until land
                d.v = np.array([0.5, 0.0, 0.0])
            elif kind == 'jump':
                d.bias = np.array([0.5, 0.0, 0.0])
            elif kind == 'lighthouse':
                d.lh_blind = True                        # every beam blocked: IMU only, drifts

    # ---- physics ------------------------------------------------------------------------
    def _update_estimates(self, dt):
        for d in self.all.values():
            if d.lh_blind:
                level, n_bs = NONE, 0
            elif self.lh is not None:
                level, n_bs, _ = self.lh.quality(d.p)
            else:
                level, n_bs = GOOD, 4
            d.est_err.update(level, n_bs, dt)
            if d.flying and d.name in self.names:
                tl = self.lh_time.setdefault(d.name, {})
                tl[level] = tl.get(level, 0.0) + dt

    def _step(self, dt):
        self._apply_injections()
        if self._steps % LH_EVERY == 0:
            self._update_estimates(dt * LH_EVERY)
        self._steps += 1
        flying = [d for d in self.all.values() if d.flying or d.mode == 'falling']
        for d in self.all.values():
            if d.mode == 'ground' or d.mode == 'crashed':
                continue
            if d.flying:
                d.flight_time += dt
            # watchdog for streamed setpoints, as in the firmware commander
            if d.mode in ('track', 'level') and d.last_cmd is not None:
                silent = self.t - d.last_cmd
                if silent > WATCHDOG_CUT:
                    d.mode = 'falling'
                elif silent > WATCHDOG_LEVEL:
                    d.mode = 'level'
            if d.mode == 'hl':
                t0, z0, z1, dur = d.hl
                s, _ = s_profile((self.t - t0) / dur)
                d.ref[2] = z0 + (z1 - z0) * s
                if self.t - t0 >= dur and z1 <= self.starts.get(d.name, (0, 0, 0))[2] + 0.02:
                    d.mode, d.p[2], d.v[:] = 'ground', z1, 0.0
                    continue
            if d.mode == 'falling':
                acc = np.array([0.0, 0.0, -9.81])
            elif d.mode == 'flyaway':
                acc = np.zeros(3)
            elif d.mode == 'level':
                acc = -2.0 * d.v                       # holds attitude level, drifts to a stop
            else:
                acc = WN ** 2 * (d.ref - d.est) - 2 * ZETA * WN * d.v   # steers by its estimate
                acc += self.rng.normal(0, 0.05, 3)    # air disturbance
            for o in flying:                           # downwash from drones above
                if o is d:
                    continue
                dz = o.p[2] - d.p[2]
                r = np.hypot(*(o.p[:2] - d.p[:2]))
                if 0 < dz < DOWNWASH_DEPTH and r < DOWNWASH_R:
                    acc[2] -= DOWNWASH_ACC * (1 - r / DOWNWASH_R) * (1 - dz / DOWNWASH_DEPTH)
            d.v += acc * dt
            d.p += (d.v + d.drift) * dt
            if d.p[2] <= 0.0 and d.mode in ('falling', 'level', 'track'):
                d.p[2], d.v[:] = 0.0, 0.0
                d.mode = 'crashed' if d.mode == 'falling' else d.mode
        self.t += dt
        self._track_true_separation()
        if self.t >= self._next_tel - 1e-9:
            self._next_tel = self.t + arena.TELEMETRY_PERIOD_MS / 1000
            self._telemetry()

    def _track_true_separation(self):
        air = [d for d in self.all.values() if d.name in self.names and d.p[2] > 0.05]
        e = np.array([arena.R_XY, arena.R_XY, arena.R_Z])
        for i in range(len(air)):
            for j in range(i + 1, len(air)):
                m = float(np.linalg.norm((air[i].p - air[j].p) / e))
                self.min_true_metric = min(self.min_true_metric, m)

    def _telemetry(self):
        if self.state is None:
            return
        for n in self.names:
            d = self.all[n]
            if not d.link_up or self.rng.random() < self.packet_loss:
                continue
            self.state.update(n, pos=d.est, vel=d.v + d.drift, vbat=d.vbat(), n_bs=d.est_err.n_bs)
            self.state.update_link(n, link_quality=100 * (1 - self.packet_loss))

    def true_positions(self):
        return {n: self.all[n].p.copy() for n in self.names}
